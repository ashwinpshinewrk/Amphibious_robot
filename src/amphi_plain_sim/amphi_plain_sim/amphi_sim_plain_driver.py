"""Webots ROS 2 driver for the dual-screw amphibious robot.

This driver supports Twist commands in the base_link frame:
  linear.x  : forward (+) / backward (-) screw mode
  linear.y  : left (+) / right (-) crab-crawl mode
  angular.z : counter-clockwise (+) / clockwise (-) in-place spin

Important simulation detail:
The supplied Webots world gives the screw contact material zero Coulomb friction.
Consequently the screw meshes cannot generate reliable ground traction by contact
alone. This driver therefore uses a bounded body-velocity controller to emulate
planar propulsion, while commanding the visible screw motors using the motion
patterns described in the attached paper. This is a useful control simulation,
not a calibrated soil/fluid contact model.
"""

import math

import rclpy
from geometry_msgs.msg import TransformStamped, Twist
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster

SCREW_Y = 0.20263  # screw centre offset from body centre , given by Webots
MAX_SCREW_SPEED = 30.0  # MAX VELO rad/s

ODOM_RATE_HZ = 50.0
ODOM_FRAME = "odom"
BASE_FRAME = "base_link"
# Command limits, direction and signs to be noted if porbelm
# TODO struct or class
MAX_LINEAR_X = 0.35       # m/s
MAX_LINEAR_Y = 0.35       # m/s
MAX_ANGULAR_Z = 1.0       # rad/s
COMMAND_TIMEOUT = 0.50    # s for /cmd_vel , sometimes BUGGY

# Screw-speed mixing (rad/s per unit of requested body velocity).
# Paper motion patterns:
#   forward/back: opposite motor signs
#   crab crawl:   same motor signs
# A yaw command is also mixed into the screw speeds for a visible spin command.
FORWARD_GAIN = 20.0
LATERAL_GAIN = 20.0
SPIN_GAIN = 15.0

# ---------------------------------------------------------------------------
# Emulated planar dynamics.
# Effective mass includes the body and both screw solids (4 + 1.5 + 1.5 kg).
# The yaw inertia is an estimate; these gains control response, not a measured
# physical model. Acceleration limits keep command changes stable at 8 ms steps.
# ---------------------------------------------------------------------------
EFFECTIVE_MASS = 7.0      # kg
YAW_INERTIA = 0.22        # kg m^2, rough estimate from the supplied geometry
LINEAR_RESPONSE_TIME = 0.25   # s
ANGULAR_RESPONSE_TIME = 0.20  # s
MAX_LINEAR_ACCEL = 1.2        # m/s^2
MAX_ANGULAR_ACCEL = 2.0        # rad/s^2


def clamp(value: float, limit: float) -> float:
    return max(-limit, min(limit, value))


def wrap_angle(angle: float) -> float:
    return math.atan2(math.sin(angle), math.cos(angle))


def body_velocity_from_world(orientation, world_velocity):
    """Convert a world-frame 3-vector to the robot's local frame (R^T * v)."""
#TODO Optimized dont touch
    return [
        sum(orientation[row * 3 + col] * world_velocity[row] for row in range(3))
        for col in range(3)
    ]


class PlainDriver:
    """webots_ros2_driver-compatible Python controller plugin."""
#TODO convert from generated to our own??
    def init(self, webots_node, properties):
        self.__robot = webots_node.robot

        # Look up the motors by the exact names in plain_world.wbt.
        try:
            self.__left_motor = self.__robot.getDevice("left_screw_motor")
            self.__right_motor = self.__robot.getDevice("right_screw_motor")
        except Exception as exc:  # report the problem rather than silently failing
            print(f"[amphi] ERROR: could not get screw motors: {exc}")
            self.__left_motor = None
            self.__right_motor = None

        if self.__left_motor is not None and self.__right_motor is not None:
            for motor in (self.__left_motor, self.__right_motor):
                motor.setPosition(float("inf"))
                motor.setVelocity(0.0)
        else:
            print("[amphi] ERROR: expected left_screw_motor and right_screw_motor in Webots.")

        # plain_world.wbt marks the Robot as supervisor TRUE; getSelf() provides
        # the robot Node needed to read ground-truth pose/velocity and apply force.
        self.__body = self.__robot.getSelf() if hasattr(self.__robot, "getSelf") else None
        if self.__body is None:
            print("[amphi] ERROR: robot self-node unavailable; emulated motion/odom disabled.")

        self.__target_twist = Twist()
        self.__last_cmd_time = float(self.__robot.getTime())
        self.__last_odom_time = -1.0
        self.__last_diag_time = -10.0
        self.__odom_origin = None  # (world_x, world_y, initial_yaw)

        if not rclpy.ok():
            rclpy.init(args=None)
        self.__node = rclpy.create_node("amphi_sim_plain_driver")
        self.__cmd_sub = self.__node.create_subscription(
            Twist, "/cmd_vel", self.__cmd_vel_callback, 10
        )
        self.__odom_pub = self.__node.create_publisher(Odometry, "/odom", 10)
        self.__tf_broadcaster = TransformBroadcaster(self.__node)

        print(
            "[amphi] Dual-screw driver ready: /cmd_vel (x=forward, y=crab, "
            "z=spin), /odom and odom->base_link TF."
        )

    def __cmd_vel_callback(self, twist: Twist):
        self.__target_twist = twist
        self.__last_cmd_time = float(self.__robot.getTime())

    def __read_command(self):
        """Clamp the command and fail safe to stop after a command timeout."""
        now = float(self.__robot.getTime())
        age = now - self.__last_cmd_time
        if age < 0.0 or age > COMMAND_TIMEOUT:
            return 0.0, 0.0, 0.0

        vx = clamp(float(self.__target_twist.linear.x), MAX_LINEAR_X)
        vy = clamp(float(self.__target_twist.linear.y), MAX_LINEAR_Y)
        wz = clamp(float(self.__target_twist.angular.z), MAX_ANGULAR_Z)
        return vx, vy, wz

    def __mix_screw_speeds(self, vx: float, vy: float, wz: float):
        """Map requested motions into screw rotation patterns, then scale together.

        Opposite signs produce screw mode; equal signs produce crab mode. Adding
        the yaw term supports combined commands and diagonal commands (one screw
        can reach zero when the components cancel). Common scaling preserves the
        relative mix when the 30 rad/s motor limit is reached.
        """
        left = FORWARD_GAIN * vx + LATERAL_GAIN * vy + SPIN_GAIN * wz
        right = -FORWARD_GAIN * vx + LATERAL_GAIN * vy + SPIN_GAIN * wz
        peak = max(abs(left), abs(right))
        scale = min(1.0, MAX_SCREW_SPEED / peak) if peak > 1e-9 else 1.0
        return left * scale, right * scale, scale

    def __publish_odom(self, pos, orientation, local_velocity, local_angular_velocity_z):
        sim_time = float(self.__robot.getTime())
        if sim_time - self.__last_odom_time < 1.0 / ODOM_RATE_HZ:
            return
        self.__last_odom_time = sim_time

        # Webots orientation is a row-major local-to-world rotation matrix.
        yaw_world = math.atan2(orientation[3], orientation[0])
        if self.__odom_origin is None:
            self.__odom_origin = (pos[0], pos[1], yaw_world)

        origin_x, origin_y, origin_yaw = self.__odom_origin
        dx = pos[0] - origin_x
        dy = pos[1] - origin_y
        cos0 = math.cos(origin_yaw)
        sin0 = math.sin(origin_yaw)
        x_odom = cos0 * dx + sin0 * dy
        y_odom = -sin0 * dx + cos0 * dy
        yaw_odom = wrap_angle(yaw_world - origin_yaw)

        # Use Webots simulation time, rather than wall-clock time, for stamped data.
        stamp = self.__node.get_clock().now().to_msg()
        stamp.sec = int(sim_time)
        stamp.nanosec = int((sim_time - int(sim_time)) * 1e9)
        if stamp.nanosec >= 1_000_000_000:
            stamp.sec += 1
            stamp.nanosec -= 1_000_000_000

        qz = math.sin(yaw_odom / 2.0)
        qw = math.cos(yaw_odom / 2.0)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = ODOM_FRAME
        tf.child_frame_id = BASE_FRAME
        tf.transform.translation.x = x_odom
        tf.transform.translation.y = y_odom
        tf.transform.translation.z = 0.0
        tf.transform.rotation.x = 0.0
        tf.transform.rotation.y = 0.0
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.__tf_broadcaster.sendTransform(tf)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = ODOM_FRAME
        odom.child_frame_id = BASE_FRAME
        odom.pose.pose.position.x = x_odom
        odom.pose.pose.position.y = y_odom
        odom.pose.pose.position.z = 0.0
        odom.pose.pose.orientation.x = 0.0
        odom.pose.pose.orientation.y = 0.0
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        # nav_msgs/Odometry twist is expressed in child_frame_id (base_link).
        odom.twist.twist.linear.x = local_velocity[0]
        odom.twist.twist.linear.y = local_velocity[1]
        odom.twist.twist.linear.z = 0.0
        odom.twist.twist.angular.x = 0.0
        odom.twist.twist.angular.y = 0.0
        odom.twist.twist.angular.z = local_angular_velocity_z
        self.__odom_pub.publish(odom)

    def step(self):
        rclpy.spin_once(self.__node, timeout_sec=0.0)

        if self.__left_motor is None or self.__right_motor is None:
            return

        vx_requested, vy_requested, wz_requested = self.__read_command()
        left_speed, right_speed, motor_scale = self.__mix_screw_speeds(
            vx_requested, vy_requested, wz_requested
        )
        # If the mixed motor demand saturates, scale the emulated body command
        # by the same factor so the body cannot exceed the available screw speed.
        vx_cmd = vx_requested * motor_scale
        vy_cmd = vy_requested * motor_scale
        wz_cmd = wz_requested * motor_scale
        self.__left_motor.setVelocity(left_speed)
        self.__right_motor.setVelocity(right_speed)

        if self.__body is None:
            return

        # Read world pose and velocities. Webots uses a 3x3 row-major orientation.
        world_velocity = self.__body.getVelocity()  # [vx, vy, vz, wx, wy, wz]
        orientation = self.__body.getOrientation()
        position = self.__body.getPosition()
        local_velocity = body_velocity_from_world(orientation, world_velocity[:3])
        local_angular_velocity = body_velocity_from_world(orientation, world_velocity[3:])
        local_wz = local_angular_velocity[2]

        # The screw contact material in plain_world.wbt has zero Coulomb friction.
        # Therefore, emulate the requested x/y/yaw body motion explicitly rather
        # than pretending the screw collision meshes supply realistic traction.
        # The bounded velocity feedback also lets crawl and spin be commanded
        # independently, even though both use equal-sign screw rotation patterns.
        ax = clamp(
            (vx_cmd - local_velocity[0]) / LINEAR_RESPONSE_TIME,
            MAX_LINEAR_ACCEL,
        )
        ay = clamp(
            (vy_cmd - local_velocity[1]) / LINEAR_RESPONSE_TIME,
            MAX_LINEAR_ACCEL,
        )
        alpha_z = clamp(
            (wz_cmd - local_wz) / ANGULAR_RESPONSE_TIME,
            MAX_ANGULAR_ACCEL,
        )

        self.__body.addForce(
            [EFFECTIVE_MASS * ax, EFFECTIVE_MASS * ay, 0.0], True
        )
        self.__body.addTorque([0.0, 0.0, YAW_INERTIA * alpha_z], True)

        self.__publish_odom(position, orientation, local_velocity, local_wz)

        sim_time = float(self.__robot.getTime())
        if (
            sim_time - self.__last_diag_time >= 1.0
            and (abs(vx_cmd) > 1e-3 or abs(vy_cmd) > 1e-3 or abs(wz_cmd) > 1e-3)
        ):
            self.__last_diag_time = sim_time
            print(
                "[amphi] cmd vx=%+.2f vy=%+.2f wz=%+.2f | "
                "screws L=%+.1f R=%+.1f rad/s scale=%.2f | "
                "body vx=%+.2f vy=%+.2f wz=%+.2f"
                % (
                    vx_cmd,
                    vy_cmd,
                    wz_cmd,
                    left_speed,
                    right_speed,
                    motor_scale,
                    local_velocity[0],
                    local_velocity[1],
                    local_wz,
                )
            )


def main():
    # This file is loaded as a webots_ros2_driver plugin; Webots calls init() and
    # step(). This entry point is only here to make direct execution less confusing.
    print("Load PlainDriver through webots_ros2_driver; do not run it as a standalone node.")


if __name__ == "__main__":
    main()
