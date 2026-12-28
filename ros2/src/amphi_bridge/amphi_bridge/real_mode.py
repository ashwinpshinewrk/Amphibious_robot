import math
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from sensor_msgs.msg import Imu, MagneticField
from nav_msgs.msg import Odometry
from amphi_interfaces.msg import EspTelemetryRaw, SystemState


class RealBridgeHandler:
    def __init__(self, node):
        self.node = node
        self.wheel_sep = node.get_parameter('wheel_separation').value
        self.stale_sec = node.get_parameter('telemetry_stale_sec').value
        self.odom_frame = node.get_parameter('odom_frame').value
        self.base_frame = node.get_parameter('base_frame').value
        self.imu_frame = node.get_parameter('imu_frame').value

        # Default medium from config override until /system/state publishes
        override_str = node.get_parameter('medium_override').value.strip().lower()
        self.medium = (
            SystemState.MEDIUM_WATER if override_str == 'water'
            else SystemState.MEDIUM_LAND
        )

        self.accel_cov = node.get_parameter('accel_covariance').value
        self.gyro_cov = node.get_parameter('gyro_covariance').value
        self.mag_cov = node.get_parameter('mag_covariance').value
        self.twist_cov = node.get_parameter('odom_twist_covariance').value

        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_seq = None
        self.last_stamp = None

        esp_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.telem_sub = node.create_subscription(
            EspTelemetryRaw, '/esp/telemetry_raw', self._telem_cb, esp_qos
        )
        self.state_sub = node.create_subscription(
            SystemState, '/system/state', self._state_cb, 10
        )

        self.imu_pub = node.create_publisher(Imu, '/imu/data_raw', 10)
        self.mag_pub = node.create_publisher(MagneticField, '/imu/mag', 10)
        self.odom_pub = node.create_publisher(Odometry, '/odometry/wheel', 10)

    def _state_cb(self, msg: SystemState):
        self.medium = msg.medium

    def _reset_odom(self):
        self.x = 0.0
        self.y = 0.0
        self.yaw = 0.0
        self.last_stamp = None

    def _telem_cb(self, msg: EspTelemetryRaw):
        now = self.node.get_clock().now()
        stamp_msg = now.to_msg()

        # 1. Detect ESP32 reboot via backwards sequence number
        if self.last_seq is not None and msg.seq < self.last_seq:
            if (self.last_seq - msg.seq) > 1000:
                self.node.get_logger().warn(
                    f'ESP32 reboot detected (seq {self.last_seq} -> {msg.seq}). Resetting odometry.'
                )
                self._reset_odom()
        self.last_seq = msg.seq

        # 2. Publish /imu/data_raw (orientation_covariance[0] = -1 marks no orientation)
        imu = Imu()
        imu.header.stamp = stamp_msg
        imu.header.frame_id = self.imu_frame
        imu.orientation_covariance[0] = -1.0

        imu.angular_velocity.x = float(msg.gyro[0])
        imu.angular_velocity.y = float(msg.gyro[1])
        imu.angular_velocity.z = float(msg.gyro[2])
        imu.angular_velocity_covariance[0] = self.gyro_cov[0]
        imu.angular_velocity_covariance[4] = self.gyro_cov[1]
        imu.angular_velocity_covariance[8] = self.gyro_cov[2]

        imu.linear_acceleration.x = float(msg.accel[0])
        imu.linear_acceleration.y = float(msg.accel[1])
        imu.linear_acceleration.z = float(msg.accel[2])
        imu.linear_acceleration_covariance[0] = self.accel_cov[0]
        imu.linear_acceleration_covariance[4] = self.accel_cov[1]
        imu.linear_acceleration_covariance[8] = self.accel_cov[2]
        self.imu_pub.publish(imu)

        # 3. Publish /imu/mag (convert microtesla -> Tesla)
        mag = MagneticField()
        mag.header.stamp = stamp_msg
        mag.header.frame_id = self.imu_frame
        mag.magnetic_field.x = float(msg.mag[0]) * 1e-6
        mag.magnetic_field.y = float(msg.mag[1]) * 1e-6
        mag.magnetic_field.z = float(msg.mag[2]) * 1e-6
        mag.magnetic_field_covariance[0] = self.mag_cov[0]
        mag.magnetic_field_covariance[4] = self.mag_cov[1]
        mag.magnetic_field_covariance[8] = self.mag_cov[2]
        self.mag_pub.publish(mag)

        # 4. Publish /odometry/wheel (ONLY on land)
        if self.medium != SystemState.MEDIUM_LAND:
            self.last_stamp = now
            return

        vx = 0.5 * (msg.right_wheel_speed + msg.left_wheel_speed)
        wz = (msg.right_wheel_speed - msg.left_wheel_speed) / self.wheel_sep

        if self.last_stamp is not None:
            dt = (now - self.last_stamp).nanoseconds * 1e-9
            if 0.0 < dt <= self.stale_sec:
                self.yaw += wz * dt
                self.x += vx * math.cos(self.yaw) * dt
                self.y += vx * math.sin(self.yaw) * dt
            elif dt > self.stale_sec:
                self.node.get_logger().warn(
                    f'Telemetry gap ({dt:.3f}s > {self.stale_sec}s); skipping integration step.'
                )

        self.last_stamp = now

        odom = Odometry()
        odom.header.stamp = stamp_msg
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame

        odom.pose.pose.position.x = self.x
        odom.pose.pose.position.y = self.y
        odom.pose.pose.orientation.z = math.sin(self.yaw * 0.5)
        odom.pose.pose.orientation.w = math.cos(self.yaw * 0.5)

        odom.twist.twist.linear.x = vx
        odom.twist.twist.angular.z = wz
        odom.twist.covariance[0] = self.twist_cov[0]
        odom.twist.covariance[7] = self.twist_cov[1]
        odom.twist.covariance[14] = self.twist_cov[2]
        odom.twist.covariance[21] = self.twist_cov[3]
        odom.twist.covariance[28] = self.twist_cov[4]
        odom.twist.covariance[35] = self.twist_cov[5]

        self.odom_pub.publish(odom)
