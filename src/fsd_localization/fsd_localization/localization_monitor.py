"""Publish /as/localization_ok = is the fused global pose trustworthy?

The AS state machine gates Ready/R2D on this so the car will not arm with a
stale or diverged pose. "OK" means /odometry/filtered is arriving fresh AND its
planar position covariance is below a threshold. This is a safety lever, not a
precise quality metric - tune the thresholds on the car.
"""

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from std_msgs.msg import Bool


class LocalizationMonitor(Node):
    def __init__(self):
        super().__init__("localization_monitor")
        self.declare_parameter("odom_topic", "/odometry/filtered")
        self.declare_parameter("max_age", 0.3)            # s since last odom
        self.declare_parameter("max_position_cov", 4.0)   # m^2 on x or y
        self.declare_parameter("rate", 10.0)

        self.max_age = float(self.get_parameter("max_age").value)
        self.max_cov = float(self.get_parameter("max_position_cov").value)
        self.last_odom = None
        self.last_cov_ok = False

        self.create_subscription(
            Odometry, self.get_parameter("odom_topic").value, self._on_odom, 20)
        self.pub = self.create_publisher(Bool, "/as/localization_ok", 10)
        self.create_timer(1.0 / float(self.get_parameter("rate").value), self._tick)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_odom(self, msg):
        self.last_odom = self._now()
        cov = msg.pose.covariance
        self.last_cov_ok = (cov[0] <= self.max_cov and cov[7] <= self.max_cov)

    def _tick(self):
        fresh = self.last_odom is not None and (self._now() - self.last_odom) <= self.max_age
        self.pub.publish(Bool(data=bool(fresh and self.last_cov_ok)))


def main(args=None):
    rclpy.init(args=args)
    node = LocalizationMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
