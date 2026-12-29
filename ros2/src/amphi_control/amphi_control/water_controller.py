import math
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
from geometry_msgs.msg import Twist
from sensor_msgs.msg import NavSatFix, NavSatStatus, Imu
from geographic_msgs.msg import GeoPath
from amphi_interfaces.msg import SystemState, WaterStatus

EARTH_RADIUS_M = 6378137.0  # WGS-84 equatorial radius (m)


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


class WaterControllerNode(Node):
    def __init__(self):
        super().__init__('water_controller')

        # Parameters
        self.declare_parameter('arrival_radius_m', 3.0)
        self.declare_parameter('kp_angular', 1.2)
        self.declare_parameter('max_linear_speed', 0.8)
        self.declare_parameter('max_angular_speed', 0.6)
        self.declare_parameter('magnetic_declination_rad', 0.0)
        self.declare_parameter('sensor_timeout_s', 2.0)

        self.arrival_radius = float(self.get_parameter('arrival_radius_m').value)
        self.kp_ang = float(self.get_parameter('kp_angular').value)
        self.max_lin = float(self.get_parameter('max_linear_speed').value)
        self.max_ang = float(self.get_parameter('max_angular_speed').value)
        self.mag_declination = float(self.get_parameter('magnetic_declination_rad').value)
        self.sensor_timeout_s = float(self.get_parameter('sensor_timeout_s').value)

        # Vehicle & mission state
        self.control_mode = SystemState.MODE_STOPPED
        self.medium = SystemState.MEDIUM_LAND

        self.lat = 0.0
        self.lon = 0.0
        self.has_valid_fix = False
        self.last_fix_time = None

        self.yaw = 0.0  # True ENU yaw (rad): 0 = East, +pi/2 = North
        self.has_imu = False
        self.last_imu_time = None

        self.waypoints = []  # List of (lat, lon) tuples in degrees
        self.wp_idx = 0
        self.status_state = WaterStatus.STATE_IDLE
        self.last_dist = 0.0
        self.last_bearing_err = 0.0

        # QoS profiles
        sensor_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            durability=DurabilityPolicy.VOLATILE,
            history=HistoryPolicy.KEEP_LAST,
            depth=10,
        )
        wp_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1,
        )

        # Subscriptions & publishers
        self.state_sub = self.create_subscription(
            SystemState, '/system/state', self._state_cb, 10
        )
        self.gps_sub = self.create_subscription(
            NavSatFix, '/gps/fix', self._gps_cb, sensor_qos
        )
        self.imu_sub = self.create_subscription(
            Imu, '/imu/data', self._imu_cb, sensor_qos
        )
        self.wp_sub = self.create_subscription(
            GeoPath, '/water/waypoints', self._wp_cb, wp_qos
        )

        self.cmd_pub = self.create_publisher(Twist, '/cmd_vel_water', 10)
        self.status_pub = self.create_publisher(WaterStatus, '/water/status', 10)

        # Timers: 20 Hz control loop, 2 Hz status loop
        self.control_timer = self.create_timer(0.05, self._control_loop)
        self.status_timer = self.create_timer(0.5, self._status_loop)

    def _is_water_auto(self) -> bool:
        return (
            self.medium == SystemState.MEDIUM_WATER
            and self.control_mode == SystemState.MODE_AUTO
        )

    def _clear_route_to_idle(self, log_msg: str = ''):
        if self.waypoints or self.status_state != WaterStatus.STATE_IDLE:
            self.waypoints = []
            self.wp_idx = 0
            self.last_dist = 0.0
            self.last_bearing_err = 0.0
            self.status_state = WaterStatus.STATE_IDLE
            if log_msg:
                self.get_logger().info(log_msg)

    def _state_cb(self, msg: SystemState):
        self.control_mode = msg.control_mode
        self.medium = msg.medium

        # Leaving WATER + AUTO immediately cancels any active/loaded route
        if not self._is_water_auto():
            self._clear_route_to_idle('Left WATER+AUTO mode; cleared water waypoints and returned to IDLE.')

    def _gps_cb(self, msg: NavSatFix):
        fix_ok = (
            msg.status.status >= NavSatStatus.STATUS_FIX
            and math.isfinite(msg.latitude)
            and math.isfinite(msg.longitude)
        )
        if not fix_ok:
            self.has_valid_fix = False
            return

        self.lat = float(msg.latitude)
        self.lon = float(msg.longitude)
        self.has_valid_fix = True
        self.last_fix_time = self.get_clock().now()

    def _imu_cb(self, msg: Imu):
        q = msg.orientation
        if not all(math.isfinite(v) for v in (q.x, q.y, q.z, q.w)):
            return

        raw_yaw = math.atan2(
            2.0 * (q.w * q.z + q.x * q.y),
            1.0 - 2.0 * (q.y * q.y + q.z * q.z),
        )
        # Single place where magnetic declination is applied to align IMU yaw with true ENU
        self.yaw = wrap_angle(raw_yaw + self.mag_declination)
        self.has_imu = True
        self.last_imu_time = self.get_clock().now()

    def _wp_cb(self, msg: GeoPath):
        # Empty list cancels the current route and returns to IDLE
        if not msg.poses:
            self._clear_route_to_idle('Received empty water waypoint list; route cancelled (IDLE).')
            return

        # Reject loading routes unless actively in WATER + AUTO
        if not self._is_water_auto():
            self.status_state = WaterStatus.STATE_REJECTED
            self.get_logger().warn('Rejected water waypoints: system is not in WATER + AUTO mode.')
            return

        parsed = []
        for pose_stamped in msg.poses:
            pos = pose_stamped.pose.position
            if not (math.isfinite(pos.latitude) and math.isfinite(pos.longitude)):
                self.status_state = WaterStatus.STATE_REJECTED
                self.get_logger().warn('Rejected water waypoints: non-finite latitude/longitude.')
                return
            parsed.append((float(pos.latitude), float(pos.longitude)))

        self.waypoints = parsed
        self.wp_idx = 0
        self.last_dist = 0.0
        self.last_bearing_err = 0.0
        self.status_state = WaterStatus.STATE_RUNNING
        self.get_logger().info(f'Loaded {len(self.waypoints)} water waypoints.')

    def _sensors_fresh(self) -> bool:
        if not (self.has_valid_fix and self.has_imu):
            return False
        if self.last_fix_time is None or self.last_imu_time is None:
            return False

        now = self.get_clock().now()
        fix_age = (now - self.last_fix_time).nanoseconds * 1e-9
        imu_age = (now - self.last_imu_time).nanoseconds * 1e-9
        return (0.0 <= fix_age <= self.sensor_timeout_s) and (0.0 <= imu_age <= self.sensor_timeout_s)

    def _latlon_to_local_en(self, target_lat_deg: float, target_lon_deg: float):
        """Convert target (lat, lon) to local East/North metres relative to current fix."""
        lat0 = math.radians(self.lat)
        dlat = math.radians(target_lat_deg - self.lat)
        dlon = math.radians(target_lon_deg - self.lon)

        east_m = EARTH_RADIUS_M * math.cos(lat0) * dlon
        north_m = EARTH_RADIUS_M * dlat
        return east_m, north_m

    def _control_loop(self):
        # Guard against mode transitions even if a callback order edge case occurs
        if not self._is_water_auto():
            self._clear_route_to_idle()
            return

        if self.status_state != WaterStatus.STATE_RUNNING or self.wp_idx >= len(self.waypoints):
            return

        # Stop publishing cmd_vel if GPS fix is invalid or GPS/IMU data is older than ~2 s
        if not self._sensors_fresh():
            self.get_logger().warn(
                'GPS fix invalid or GPS/IMU stale (>2 s); halting /cmd_vel_water output.',
                throttle_duration_sec=2.0,
            )
            return

        target_lat, target_lon = self.waypoints[self.wp_idx]
        dx, dy = self._latlon_to_local_en(target_lat, target_lon)  # dx = East (m), dy = North (m)
        dist = math.hypot(dx, dy)
        target_yaw = math.atan2(dy, dx)
        bearing_err = wrap_angle(target_yaw - self.yaw)

        self.last_dist = float(dist)
        self.last_bearing_err = float(bearing_err)

        if dist <= self.arrival_radius:
            self.wp_idx += 1
            if self.wp_idx >= len(self.waypoints):
                self.status_state = WaterStatus.STATE_ARRIVED
                self.last_dist = 0.0
                self.last_bearing_err = 0.0
                self.get_logger().info('Final water waypoint reached.')
            return

        ang_cmd = max(-self.max_ang, min(self.max_ang, self.kp_ang * bearing_err))
        # Slow down forward thrust during sharp turns
        heading_scale = max(0.0, math.cos(bearing_err))
        lin_cmd = min(self.max_lin, 0.6 * dist) * heading_scale

        twist = Twist()
        twist.linear.x = float(lin_cmd)
        twist.angular.z = float(ang_cmd)
        self.cmd_pub.publish(twist)

    def _status_loop(self):
        status = WaterStatus()
        status.state = self.status_state
        status.waypoint_index = self.wp_idx
        status.waypoint_count = len(self.waypoints)
        status.distance_to_target = float(self.last_dist)
        status.bearing_error = float(self.last_bearing_err)
        self.status_pub.publish(status)


def main(args=None):
    rclpy.init(args=args)
    node = WaterControllerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()

