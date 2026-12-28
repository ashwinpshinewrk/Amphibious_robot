import rclpy
from rclpy.node import Node
from amphi_bridge.sim_mode import SimBridgeHandler
from amphi_bridge.real_mode import RealBridgeHandler

class EspBridgeNode(Node):
    def __init__(self):
        super().__init__('esp_bridge')
        
        self.declare_parameter('sim', True)
        self.declare_parameter('wheel_separation', 0.35)
        self.declare_parameter('cmd_timeout_sec', 0.5)
        self.declare_parameter('telemetry_stale_sec', 0.15)
        self.declare_parameter('telemetry_rate_hz', 30.0)
        self.declare_parameter('odom_frame', 'odom')
        self.declare_parameter('base_frame', 'base_frame')
        self.declare_parameter('imu_frame', 'imu_link')
        self.declare_parameter('medium_override', 'land')
        
        self.declare_parameter('accel_covariance', [0.04, 0.04, 0.04])
        self.declare_parameter('gyro_covariance', [0.01, 0.01, 0.01])
        self.declare_parameter('mag_covariance', [1e-12, 1e-12, 1e-12])
        self.declare_parameter('odom_twist_covariance', [0.01, 0.01, 0.0, 0.0, 0.0, 0.02])

        is_sim = self.get_parameter('sim').value
        if is_sim:
            self.get_logger().info('Starting esp_bridge in SIM mode (standing in for ESP32).')
            self.handler = SimBridgeHandler(self)
        else:
            self.get_logger().info('Starting esp_bridge in REAL mode (translating ESP32 telemetry).')
            self.handler = RealBridgeHandler(self)

def main(args=None):
    rclpy.init(args=args)
    node = EspBridgeNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()
