"""Publish wheel/vehicle speed (from CAN) as an Odometry message for the EKF.

robot_localization fuses velocity, so this only fills twist.linear.x with the
measured forward speed and marks everything else as unobserved (large
covariance). Orientation, yaw rate, and global position come from the IMU and
GPS in the EKF; this node just contributes the forward-speed channel.
"""

import rclpy
from rclpy.node import Node

from std_msgs.msg import Float64
from nav_msgs.msg import Odometry


class WheelOdometry(Node):
    def __init__(self):
        super().__init__("wheel_odometry")
        self.declare_parameter("speed_topic", "/vehicle/speed")
        self.declare_parameter("odom_topic", "/odometry/wheels")
        self.declare_parameter("odom_frame", "odom")
        self.declare_parameter("base_frame", "base_link")
        self.declare_parameter("rate", 50.0)
        self.declare_parameter("speed_variance", 0.04)

        self.odom_frame = self.get_parameter("odom_frame").value
        self.base_frame = self.get_parameter("base_frame").value
        self.var = float(self.get_parameter("speed_variance").value)
        self.speed = 0.0

        self.create_subscription(
            Float64, self.get_parameter("speed_topic").value, self._on_speed, 20)
        self.pub = self.create_publisher(
            Odometry, self.get_parameter("odom_topic").value, 20)
        self.create_timer(1.0 / float(self.get_parameter("rate").value), self._publish)

    def _on_speed(self, msg):
        self.speed = msg.data

    def _publish(self):
        odom = Odometry()
        odom.header.stamp = self.get_clock().now().to_msg()
        odom.header.frame_id = self.odom_frame
        odom.child_frame_id = self.base_frame
        odom.twist.twist.linear.x = float(self.speed)
        big = 1e6
        cov = [0.0] * 36
        for i in range(6):
            cov[i * 6 + i] = big
        cov[0] = self.var          # vx is the only trusted channel
        odom.twist.covariance = cov
        pose_cov = [0.0] * 36
        for i in range(6):
            pose_cov[i * 6 + i] = big
        odom.pose.covariance = pose_cov
        self.pub.publish(odom)


def main(args=None):
    rclpy.init(args=args)
    node = WheelOdometry()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
