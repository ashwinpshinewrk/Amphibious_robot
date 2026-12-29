import time
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy, HistoryPolicy, DurabilityPolicy
from std_msgs.msg import Bool
from sensor_msgs.msg import NavSatFix
from amphi_interfaces.msg import EspTelemetryRaw, SystemState
from amphi_interfaces.srv import SetSystemState


class StateManagerNode(Node):
    def __init__(self):
        super().__init__('state_mgr')

        self.declare_parameter('link_timeout_sec', 0.5)
        self.declare_parameter('stop_timeout_sec', 1.0)
        self.declare_parameter('gps_timeout_sec', 2.0)
        self.declare_parameter('heartbeat_rate_hz', 2.0)
        self.declare_parameter('initial_medium', SystemState.MEDIUM_LAND)

        self.link_timeout = float(self.get_parameter('link_timeout_sec').value)
        self.stop_timeout = float(self.get_parameter('stop_timeout_sec').value)
        self.gps_timeout = float(self.get_parameter('gps_timeout_sec').value)
        heartbeat_hz = float(self.get_parameter('heartbeat_rate_hz').value)

        # Core state
        self.control_mode = SystemState.MODE_STOPPED
        self.medium = int(self.get_parameter('initial_medium').value)
        self.estop_latched = False

        # Monotonic timestamps (immune to /clock jumps or paused sim)
        self.last_telem_mono = None
        self.last_stop_mono = None
        self.last_gps_mono = None

        # Latest telemetry & stream snapshots
        self.stop_active = False
        self.failsafe_reason = EspTelemetryRaw.FAILSAFE_NONE
        self.battery_voltage = 0.0
        self.leak = False
        self.rc_active = False
        self._last_published_signature = None

        # QoS Profiles
        esp_qos = QoSProfile(
            reliability=ReliabilityPolicy.BEST_EFFORT,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )
        state_qos = QoSProfile(
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
            history=HistoryPolicy.KEEP_LAST,
            depth=1
        )

        # Subscriptions
        self.telem_sub = self.create_subscription(
            EspTelemetryRaw, '/esp/telemetry_raw', self._telem_cb, esp_qos
        )
        self.stop_sub = self.create_subscription(
            Bool, '/stop', self._stop_cb, 10
        )
        self.gps_sub = self.create_subscription(
            NavSatFix, '/gps/fix', self._gps_cb, 10
        )

        # Publisher & Service (contract names)
        self.state_pub = self.create_publisher(SystemState, '/system/state', state_qos)
        self.srv = self.create_service(SetSystemState, '/system/set_state', self._set_state_cb)

        # 2 Hz heartbeat timer; immediate publishes also happen on state transitions
        self.timer = self.create_timer(1.0 / heartbeat_hz, self._timer_cb)

        self._publish_state(force=True)
        self.get_logger().info('state_mgr started (transient-local /system/state, /system/set_state).')

    # --- Freshness helpers (monotonic clock) ---

    def _is_fresh(self, stamp_mono, timeout_sec: float) -> bool:
        if stamp_mono is None:
            return False
        age = time.monotonic() - stamp_mono
        return 0.0 <= age <= timeout_sec

    def _is_telem_ok(self) -> bool:
        return self._is_fresh(self.last_telem_mono, self.link_timeout)

    def _is_stop_ok(self) -> bool:
        return self._is_fresh(self.last_stop_mono, self.stop_timeout)

    def _is_gps_ok(self) -> bool:
        return self._is_fresh(self.last_gps_mono, self.gps_timeout)

    # --- Subscription callbacks ---

    def _stop_cb(self, msg: Bool):
        self.last_stop_mono = time.monotonic()
        self.stop_active = bool(msg.data)
        if self.stop_active:
            self._latch_estop('Web/operator /stop asserted.')
        self._publish_if_changed()

    def _gps_cb(self, msg: NavSatFix):
        # Status >= 0 (STATUS_FIX) indicates a valid GPS fix
        if msg.status.status >= 0:
            self.last_gps_mono = time.monotonic()
            self._publish_if_changed()

    def _telem_cb(self, msg: EspTelemetryRaw):
        self.last_telem_mono = time.monotonic()
        self.failsafe_reason = msg.failsafe_reason
        self.battery_voltage = float(msg.battery_voltage)
        self.leak = bool(msg.leak)
        self.rc_active = bool(msg.rc_active)

        # 1. Critical hardware faults latch E-Stop
        if self.leak or (self.failsafe_reason & EspTelemetryRaw.FAILSAFE_LEAK):
            self._latch_estop('Hull leak detected!')
        elif self.failsafe_reason & EspTelemetryRaw.FAILSAFE_LOW_BATTERY:
            self._latch_estop(f'Low battery ({self.battery_voltage:.1f} V)!')

        # 2. RC override or ESP32 command-timeout forces MODE_STOPPED
        if self.rc_active or (self.failsafe_reason & EspTelemetryRaw.FAILSAFE_RC_OVERRIDE):
            if self.control_mode != SystemState.MODE_STOPPED:
                self.get_logger().warn('RC override active: forcing MODE_STOPPED.')
                self.control_mode = SystemState.MODE_STOPPED

        if self.failsafe_reason & EspTelemetryRaw.FAILSAFE_CMD_TIMEOUT:
            if self.control_mode != SystemState.MODE_STOPPED:
                self.get_logger().warn('ESP32 command timeout flag active: forcing MODE_STOPPED.')
                self.control_mode = SystemState.MODE_STOPPED

        self._publish_if_changed()

    # --- State & fault helpers ---

    def _latch_estop(self, reason: str):
        if not self.estop_latched:
            self.get_logger().error(f'E-STOP LATCHED: {reason}')
        self.estop_latched = True
        self.control_mode = SystemState.MODE_STOPPED

    def _derive_warning_text(self, telem_ok: bool, stop_ok: bool) -> str:
        warnings = []
        if self.estop_latched:
            warnings.append('E-STOP LATCHED')
        if not telem_ok:
            warnings.append('No ESP32 telemetry')
        if not stop_ok:
            warnings.append('Web /stop stream lost')
        if self.stop_active:
            warnings.append('Operator /stop active')
        if self.leak or (self.failsafe_reason & EspTelemetryRaw.FAILSAFE_LEAK):
            warnings.append('Hull leak detected')
        if self.failsafe_reason & EspTelemetryRaw.FAILSAFE_LOW_BATTERY:
            warnings.append(f'Low battery ({self.battery_voltage:.1f} V)')
        if self.rc_active or (self.failsafe_reason & EspTelemetryRaw.FAILSAFE_RC_OVERRIDE):
            warnings.append('RC override active')
        if self.failsafe_reason & EspTelemetryRaw.FAILSAFE_CMD_TIMEOUT:
            warnings.append('ESP32 cmd timeout')
        return '; '.join(warnings)

    # --- Service callback (validate everything BEFORE mutating state) ---

    def _set_state_cb(self, request: SetSystemState.Request, response: SetSystemState.Response):
        # 1. Validate requested control_mode first
        if request.control_mode not in (
            SystemState.MODE_STOPPED,
            SystemState.MODE_MANUAL,
            SystemState.MODE_AUTO,
        ):
            response.accepted = False
            response.reason = f'Invalid control_mode: {request.control_mode}'
            return response

        # 2. Check whether E-Stop can be cleared (if requested) or is already latched
        will_be_latched = self.estop_latched
        if request.clear_estop:
            if self.leak or (self.failsafe_reason & EspTelemetryRaw.FAILSAFE_LEAK):
                response.accepted = False
                response.reason = 'Cannot clear E-Stop: active leak fault.'
                return response
            if self.failsafe_reason & EspTelemetryRaw.FAILSAFE_LOW_BATTERY:
                response.accepted = False
                response.reason = 'Cannot clear E-Stop: active low-battery fault.'
                return response
            if self.stop_active:
                response.accepted = False
                response.reason = 'Cannot clear E-Stop: /stop is currently true.'
                return response
            will_be_latched = False

        # 3. Validate requirements for leaving MODE_STOPPED
        if request.control_mode != SystemState.MODE_STOPPED:
            if will_be_latched:
                response.accepted = False
                response.reason = 'Cannot arm: E-Stop is latched (set clear_estop=true).'
                return response
            if not self._is_telem_ok():
                response.accepted = False
                response.reason = 'Cannot arm: ESP32 telemetry link timeout.'
                return response
            if not self._is_stop_ok():
                response.accepted = False
                response.reason = 'Cannot arm: /stop heartbeat stream missing or stale.'
                return response
            if self.stop_active:
                response.accepted = False
                response.reason = 'Cannot arm: /stop is true.'
                return response
            if self.rc_active or (self.failsafe_reason & EspTelemetryRaw.FAILSAFE_RC_OVERRIDE):
                response.accepted = False
                response.reason = 'Cannot arm: RC override is active.'
                return response

        # 4. All checks passed -> apply mutations atomically and publish immediately
        if request.clear_estop and self.estop_latched:
            self.estop_latched = False
            self.get_logger().info('E-Stop cleared.')

        if self.control_mode != request.control_mode:
            self.control_mode = request.control_mode
            self.get_logger().info(f'Switched control_mode to {self.control_mode}')

        self._publish_state(force=True)
        response.accepted = True
        response.reason = 'State updated.'
        return response

    # --- Periodic & on-change publishing ---

    # --- Periodic & on-change publishing ---

    def _timer_cb(self):
        telem_ok = self._is_telem_ok()
        stop_ok = self._is_stop_ok()

        # Latch E-Stop if telemetry or /stop link drops while robot is active
        if self.control_mode != SystemState.MODE_STOPPED:
            if not telem_ok:
                self._latch_estop('ESP32 telemetry link lost while active!')
            elif not stop_ok:
                self._latch_estop('Web /stop stream lost while active!')

        self._publish_state(force=True)

    def _publish_if_changed(self):
        self._publish_state(force=False)

    def _publish_state(self, force: bool):
        telem_ok = self._is_telem_ok()
        stop_ok = self._is_stop_ok()
        gps_ok = self._is_gps_ok()
        link_ok = telem_ok and stop_ok
        warning_text = self._derive_warning_text(telem_ok, stop_ok)

        signature = (
            self.control_mode,
            self.medium,
            self.estop_latched,
            link_ok,
            self.failsafe_reason,
            self.leak,
            self.rc_active,
            gps_ok,
            warning_text,
        )

        if not force and signature == self._last_published_signature:
            return

        self._last_published_signature = signature

        msg = SystemState()
        msg.control_mode = self.control_mode
        msg.medium = self.medium
        msg.estop_latched = self.estop_latched
        msg.link_ok = link_ok
        msg.failsafe_reason = self.failsafe_reason
        msg.battery_voltage = self.battery_voltage
        msg.leak = self.leak
        msg.rc_active = self.rc_active
        msg.gps_ok = gps_ok
        msg.warning_text = warning_text

        self.state_pub.publish(msg)


def main(args=None):
    rclpy.init(args=args)
    node = StateManagerNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
