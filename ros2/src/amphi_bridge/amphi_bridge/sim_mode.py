import rclpy
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy
from rcl_interfaces.msg import SetParametersResult
from geometry_msgs.msg import Twist
from amphi_interfaces.msg import EspCommand, EspTelemetryRaw


class SimBridgeHandler:
    def __init__(self, node):
        self.node = node
        self.cmd_timeout = node.get_parameter('cmd_timeout_sec').value
        self.rate_hz = node.get_parameter('telemetry_rate_hz').value

        # Fault parameters
        node.declare_parameter('fault_leak', False)
        node.declare_parameter('fault_low_battery', False)
        node.declare_parameter('fault_rc_override', False)
        node.declare_parameter('fault_blackout_sec', 0.0)

        self.fault_leak = node.get_parameter('fault_leak').value
        self.fault_low_battery = node.get_parameter('fault_low_battery').value
        self.fault_rc_override = node.get_parameter('fault_rc_override').value
        self.blackout_until = None

        node.add_on_set_parameters_callback(self._on_param_change)

        # State
        self.seq = 0
        self.armed = False
        self.target_vx = 0.0
        self.target_wz = 0.0
        self.last_cmd_time = None

        esp_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        self.cmd_sub = node.create_subscription(EspCommand, '/esp/cmd', self._cmd_cb, esp_qos)
        self.cmd_vel_pub = node.create_publisher(Twist, '/cmd_vel', 10)
        self.telem_pub = node.create_publisher(EspTelemetryRaw, '/esp/telemetry_raw', esp_qos)

        self.timer = node.create_timer(1.0 / self.rate_hz, self._timer_cb)

    def _on_param_change(self, params):
        for p in params:
            if p.name == 'fault_leak':
                self.fault_leak = bool(p.value)
            elif p.name == 'fault_low_battery':
                self.fault_low_battery = bool(p.value)
            elif p.name == 'fault_rc_override':
                self.fault_rc_override = bool(p.value)
            elif p.name == 'fault_blackout_sec' and p.value > 0.0:
                now = self.node.get_clock().now()
                self.blackout_until = now + rclpy.duration.Duration(seconds=float(p.value))
                self.node.get_logger().warn(f'Injecting telemetry blackout for {p.value}s')
        return SetParametersResult(successful=True)

    def _cmd_cb(self, msg: EspCommand):
        self.armed = msg.armed
        self.target_vx = msg.linear_speed
        self.target_wz = msg.angular_speed
        self.last_cmd_time = self.node.get_clock().now()

    def _timer_cb(self):
        now = self.node.get_clock().now()

        timed_out = True
        if self.last_cmd_time is not None:
            dt = (now - self.last_cmd_time).nanoseconds * 1e-9
            if dt <= self.cmd_timeout:
                timed_out = False

        # Publish /cmd_vel to Gazebo (zero when disarmed or timed out)
        twist = Twist()
        if self.armed and not timed_out:
            twist.linear.x = self.target_vx
            twist.angular.z = self.target_wz
        self.cmd_vel_pub.publish(twist)

        # Telemetry blackout injection
        if self.blackout_until is not None:
            if now < self.blackout_until:
                return
            self.blackout_until = None

        # Build synthetic /esp/telemetry_raw
        telem = EspTelemetryRaw()
        telem.seq = self.seq
        self.seq = (self.seq + 1) & 0xFFFFFFFF

        reasons = EspTelemetryRaw.FAILSAFE_NONE
        if timed_out:
            reasons |= EspTelemetryRaw.FAILSAFE_CMD_TIMEOUT
        if self.fault_rc_override:
            reasons |= EspTelemetryRaw.FAILSAFE_RC_OVERRIDE
        if self.fault_leak:
            reasons |= EspTelemetryRaw.FAILSAFE_LEAK
        if self.fault_low_battery:
            reasons |= EspTelemetryRaw.FAILSAFE_LOW_BATTERY

        telem.failsafe_reason = reasons
        telem.leak = self.fault_leak
        telem.rc_active = self.fault_rc_override
        telem.battery_voltage = 10.2 if self.fault_low_battery else 12.6

        telem.accel = [0.0, 0.0, 9.81]
        telem.gyro = [0.0, 0.0, 0.0]
        telem.mag = [25.0, -10.0, 40.0]

        self.telem_pub.publish(telem)
