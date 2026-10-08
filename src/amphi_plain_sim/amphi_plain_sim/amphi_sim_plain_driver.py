import math

import rclpy
from geometry_msgs.msg import Twist, TransformStamped
from nav_msgs.msg import Odometry
from tf2_ros import TransformBroadcaster

# ---- Geometry (from plain_world.wbt) ----
SCREW_Y = 0.20263            # lateral offset of each screw from the body centre (m)

# ---- Command -> screw spin ----
MAX_SCREW_SPEED = 30.0       # rad/s, matches maxVelocity in the world file
LINEAR_GAIN = 20.0           # screw rad/s per 1 m/s of cmd_vel.linear.x
ANGULAR_GAIN = 20.0          # screw rad/s per 1 rad/s of cmd_vel.angular.z

# Mirrored screws: opposite spin = forward, same spin = yaw.
FORWARD_SIGN_LEFT = 1.0
FORWARD_SIGN_RIGHT = -1.0
YAW_SIGN_LEFT = 1.0
YAW_SIGN_RIGHT = 1.0

# ---- Emulated screw physics ----
THRUST_PER_RAD = 2.0
THRUST_SIGN_LEFT = 1.0
THRUST_SIGN_RIGHT = -1.0
DRAG_X = 2.0 * THRUST_PER_RAD * LINEAR_GAIN
DRAG_Y = 300.0
DRAG_YAW = 2.0 * SCREW_Y * THRUST_PER_RAD * ANGULAR_GAIN

# ---- Odometry (ground truth from the Webots supervisor) ----
ODOM_RATE_HZ = 50.0
ODOM_FRAME = 'odom'
BASE_FRAME = 'base_link'


def clamp(x, limit):
    return max(-limit, min(limit, x))


def wrap_angle(a):
    return math.atan2(math.sin(a), math.cos(a))


class PlainDriver:
    def init(self, webots_node, properties):
        self.__robot = webots_node.robot

        self.__left_motor = self.__robot.getDevice('left_screw_motor')
        self.__right_motor = self.__robot.getDevice('right_screw_motor')
        if self.__left_motor is None or self.__right_motor is None:
            print("[ERROR] 'left_screw_motor' or 'right_screw_motor' not found in the Webots model!")
            self.__left_motor = self.__right_motor = None
        else:
            for m in (self.__left_motor, self.__right_motor):
                m.setPosition(float('inf'))
                m.setVelocity(0.0)

        # Needs supervisor TRUE on the Robot (already set in the world).
        self.__body = None
        if hasattr(self.__robot, 'getSelf'):
            self.__body = self.__robot.getSelf()
        if self.__body is None:
            print("[ERROR] Could not get the robot's own node; forces and odometry unavailable.")

        self.__target_twist = Twist()
        rclpy.init(args=None)
        self.__node = rclpy.create_node('amphi_sim_plain_driver')
        self.__node.create_subscription(Twist, 'cmd_vel', self.__cmd_vel_callback, 1)

        # Odometry + odom->base_link TF
        self.__odom_pub = self.__node.create_publisher(Odometry, 'odom', 10)
        self.__tf_broadcaster = TransformBroadcaster(self.__node)
        self.__odom_origin = None   # (x, y, yaw) of the robot at the first step
        self.__last_odom_time = -1.0

    def __cmd_vel_callback(self, twist):
        self.__target_twist = twist

    def __publish_odom(self, pos, R, v_local, w_local_z):
        t = self.__robot.getTime()   # simulation time, matches /clock
        if t - self.__last_odom_time < 1.0 / ODOM_RATE_HZ:
            return
        self.__last_odom_time = t

        yaw_world = math.atan2(R[3], R[0])
        if self.__odom_origin is None:
            self.__odom_origin = (pos[0], pos[1], yaw_world)
        ox, oy, oyaw = self.__odom_origin

        # World pose -> pose relative to start (odom frame origin = start pose)
        dx, dy = pos[0] - ox, pos[1] - oy
        c, s = math.cos(-oyaw), math.sin(-oyaw)
        x = c * dx - s * dy
        y = s * dx + c * dy
        yaw = wrap_angle(yaw_world - oyaw)

        stamp = self.__node.get_clock().now().to_msg()
        stamp.sec = int(t)
        stamp.nanosec = int((t - int(t)) * 1e9)

        qz, qw = math.sin(yaw / 2.0), math.cos(yaw / 2.0)

        tf = TransformStamped()
        tf.header.stamp = stamp
        tf.header.frame_id = ODOM_FRAME
        tf.child_frame_id = BASE_FRAME
        tf.transform.translation.x = x
        tf.transform.translation.y = y
        tf.transform.rotation.z = qz
        tf.transform.rotation.w = qw
        self.__tf_broadcaster.sendTransform(tf)

        odom = Odometry()
        odom.header.stamp = stamp
        odom.header.frame_id = ODOM_FRAME
        odom.child_frame_id = BASE_FRAME
        odom.pose.pose.position.x = x
        odom.pose.pose.position.y = y
        odom.pose.pose.orientation.z = qz
        odom.pose.pose.orientation.w = qw
        odom.twist.twist.linear.x = v_local[0]
        odom.twist.twist.linear.y = v_local[1]
        odom.twist.twist.angular.z = w_local_z
        self.__odom_pub.publish(odom)

    def step(self):
        rclpy.spin_once(self.__node, timeout_sec=0)
        if self.__left_motor is None:
            return

        v = self.__target_twist.linear.x
        w = self.__target_twist.angular.z

        # 1) Screw spin commands
        left = FORWARD_SIGN_LEFT * LINEAR_GAIN * v + YAW_SIGN_LEFT * ANGULAR_GAIN * w
        right = FORWARD_SIGN_RIGHT * LINEAR_GAIN * v + YAW_SIGN_RIGHT * ANGULAR_GAIN * w
        left = clamp(left, MAX_SCREW_SPEED)
        right = clamp(right, MAX_SCREW_SPEED)
        self.__left_motor.setVelocity(left)
        self.__right_motor.setVelocity(right)

        if self.__body is None:
            return

        # 2) Emulated axial thrust from each screw (robot frame, +x forward)
        thrust_left = THRUST_PER_RAD * THRUST_SIGN_LEFT * left
        thrust_right = THRUST_PER_RAD * THRUST_SIGN_RIGHT * right

        # 3) Drag in the robot frame
        vel = self.__body.getVelocity()          # [vx, vy, vz, wx, wy, wz] world frame
        R = self.__body.getOrientation()         # 3x3 row-major, local -> world
        pos = self.__body.getPosition()
        v_local = [sum(R[j * 3 + i] * vel[j] for j in range(3)) for i in range(3)]
        w_local_z = sum(R[j * 3 + 2] * vel[3 + j] for j in range(3))

        fx = thrust_left + thrust_right - DRAG_X * v_local[0]
        fy = -DRAG_Y * v_local[1]
        tz = SCREW_Y * (thrust_left - thrust_right) - DRAG_YAW * w_local_z

        self.__body.addForce([fx, fy, 0.0], True)
        self.__body.addTorque([0.0, 0.0, tz], True)

        # 4) Odometry + TF for SLAM / Nav2
        self.__publish_odom(pos, R, v_local, w_local_z)


def main():
    print('Hi from amphi_plain_sim.')


if __name__ == '__main__':
    main()
