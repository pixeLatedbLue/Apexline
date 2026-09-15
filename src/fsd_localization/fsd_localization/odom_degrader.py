#!/usr/bin/env python3
"""Republishes odometry with realistic error so the stack can be tested without a
perfect pose.

Why this exists
---------------
In this simulator `/odometry/wheels` comes from Gazebo's OdometryPublisher, which
reports the model's TRUE pose. Every result the stack has produced was therefore
obtained with a pose it will never have on the real car -- and the EKF measured as
*harmful* precisely because there was no error for it to correct.

This node sits between the simulator and the stack and injects the two error terms
that actually matter for a wheel-odometry-based estimate:

  * white noise on position and heading (sensor/quantisation noise), and
  * a slowly growing random walk (the DRIFT that makes dead reckoning unusable
    over a lap, and the thing loop closure and landmark SLAM exist to correct).

Drift is integrated in the BODY frame and scaled by distance travelled, not by
wall-clock time: a stationary car does not accumulate wheel-odometry error, and a
fast lap accumulates it just as quickly as a slow one over the same distance.

Usage
-----
    ros2 run fsd_localization odom_degrader --ros-args \
        -p in_topic:=/odometry/wheels -p out_topic:=/odometry/noisy \
        -p drift_per_100m:=1.0 -p yaw_drift_deg_per_100m:=2.0
"""

from __future__ import annotations

import math
import random

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry


def yaw_of(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class OdomDegrader(Node):
    def __init__(self):
        super().__init__("odom_degrader")
        self.declare_parameter("in_topic", "/odometry/wheels")
        self.declare_parameter("out_topic", "/odometry/noisy")
        # white noise, 1-sigma
        self.declare_parameter("pos_noise_std", 0.02)          # m
        self.declare_parameter("yaw_noise_std_deg", 0.15)      # deg
        self.declare_parameter("speed_noise_std", 0.05)        # m/s
        # random-walk drift, expressed per 100 m travelled
        self.declare_parameter("drift_per_100m", 1.0)          # m
        self.declare_parameter("yaw_drift_deg_per_100m", 2.0)  # deg
        self.declare_parameter("seed", 0)

        self.in_topic = self.get_parameter("in_topic").value
        self.out_topic = self.get_parameter("out_topic").value
        self.pos_std = float(self.get_parameter("pos_noise_std").value)
        self.yaw_std = math.radians(float(self.get_parameter("yaw_noise_std_deg").value))
        self.spd_std = float(self.get_parameter("speed_noise_std").value)
        self.drift_100 = float(self.get_parameter("drift_per_100m").value)
        self.yaw_drift_100 = math.radians(
            float(self.get_parameter("yaw_drift_deg_per_100m").value))

        self.rng = random.Random(int(self.get_parameter("seed").value))
        self.dx = self.dy = self.dyaw = 0.0      # accumulated drift
        self.prev = None

        self.pub = self.create_publisher(Odometry, self.out_topic, 20)
        self.create_subscription(Odometry, self.in_topic, self.on_odom, 20)
        self.get_logger().info(
            "degrading %s -> %s | noise %.3f m / %.2f deg | drift %.2f m and %.2f deg "
            "per 100 m travelled"
            % (self.in_topic, self.out_topic, self.pos_std,
               math.degrees(self.yaw_std), self.drift_100,
               math.degrees(self.yaw_drift_100)))

    def on_odom(self, msg):
        p = msg.pose.pose.position
        yaw = yaw_of(msg.pose.pose.orientation)

        # distance travelled since the last sample drives the random walk
        step = 0.0
        if self.prev is not None:
            step = math.hypot(p.x - self.prev[0], p.y - self.prev[1])
        self.prev = (p.x, p.y)

        if step > 0.0:
            scale = math.sqrt(step / 100.0)      # random walk grows with sqrt(distance)
            self.dx += self.rng.gauss(0.0, self.drift_100) * scale
            self.dy += self.rng.gauss(0.0, self.drift_100) * scale
            self.dyaw += self.rng.gauss(0.0, self.yaw_drift_100) * scale

        out = Odometry()
        out.header = msg.header
        out.child_frame_id = msg.child_frame_id
        out.pose.pose.position.x = p.x + self.dx + self.rng.gauss(0.0, self.pos_std)
        out.pose.pose.position.y = p.y + self.dy + self.rng.gauss(0.0, self.pos_std)
        out.pose.pose.position.z = p.z

        y = yaw + self.dyaw + self.rng.gauss(0.0, self.yaw_std)
        out.pose.pose.orientation.z = math.sin(y / 2.0)
        out.pose.pose.orientation.w = math.cos(y / 2.0)

        v = msg.twist.twist.linear
        out.twist.twist.linear.x = v.x + self.rng.gauss(0.0, self.spd_std)
        out.twist.twist.linear.y = v.y
        out.twist.twist.angular.z = msg.twist.twist.angular.z
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = OdomDegrader()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
