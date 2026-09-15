"""Adapter: /actuator/* (real-car interface) -> /cmd_vel (sim interface).

Lets control_node run in the Gazebo loop. The on-car control outputs a steering
ANGLE plus normalized throttle/brake (what the VCU/actuators consume). The sim's
Ackermann plugin instead wants a Twist (linear.x = target speed, angular.z = yaw
rate). This node models the actuators to bridge the two:

  - longitudinal: accel = throttle*max_accel - brake*max_decel, integrated into a
    speed command (clamped near the measured speed so it can't run away from
    reality), so the closed loop converges to the planner's target speed.
  - lateral: yaw_rate = v * tan(steer) / wheelbase, the kinematic relation the
    sim plugin inverts back into a steering angle.

SIM ONLY - on the car, /actuator/* go to the VCU via can_adapter, not here.
"""

import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Float64


def clip(v, lo, hi):
    return max(lo, min(hi, v))


class ActuatorToTwist(Node):
    def __init__(self):
        super().__init__("actuator_to_twist")
        self.declare_parameter("odom_topic", "/odometry/wheels")
        self.declare_parameter("cmd_topic", "/cmd_vel")
        self.declare_parameter("wheelbase", 1.58)
        self.declare_parameter("max_accel", 4.0)
        self.declare_parameter("max_decel", 8.0)
        self.declare_parameter("max_speed", 15.0)
        self.declare_parameter("rate", 50.0)
        self.declare_parameter("actuator_timeout", 0.3)
        self.declare_parameter("track_band", 2.0)   # max speed_cmd drift from real

        self.wheelbase = float(self.get_parameter("wheelbase").value)
        self.max_accel = float(self.get_parameter("max_accel").value)
        self.max_decel = float(self.get_parameter("max_decel").value)
        self.max_speed = float(self.get_parameter("max_speed").value)
        self.dt = 1.0 / float(self.get_parameter("rate").value)
        self.actuator_timeout = float(self.get_parameter("actuator_timeout").value)
        self.track_band = float(self.get_parameter("track_band").value)

        self.steer = 0.0
        self.throttle = 0.0
        self.brake = 0.0
        self.speed = 0.0          # measured (sim odom)
        self.speed_cmd = 0.0      # integrated command
        self.last_actuator = None

        self.create_subscription(Float64, "/actuator/steering_angle", self._on_steer, 10)
        self.create_subscription(Float64, "/actuator/throttle", self._on_throttle, 10)
        self.create_subscription(Float64, "/actuator/brake", self._on_brake, 10)
        self.create_subscription(
            Odometry, self.get_parameter("odom_topic").value, self._on_odom, 20)
        self.cmd_pub = self.create_publisher(
            Twist, self.get_parameter("cmd_topic").value, 10)
        self.create_timer(self.dt, self._step)

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def _on_steer(self, msg):
        self.steer = msg.data
        self.last_actuator = self._now()

    def _on_throttle(self, msg):
        self.throttle = msg.data
        self.last_actuator = self._now()

    def _on_brake(self, msg):
        self.brake = msg.data
        self.last_actuator = self._now()

    def _on_odom(self, msg):
        v = msg.twist.twist.linear
        self.speed = math.hypot(v.x, v.y)

    def _step(self):
        stale = (self.last_actuator is None
                 or (self._now() - self.last_actuator) > self.actuator_timeout)
        if stale:
            # lost the controller -> coast the command to zero
            self.speed_cmd = max(0.0, self.speed_cmd - self.max_decel * self.dt)
            self.cmd_pub.publish(Twist())
            return

        accel = self.throttle * self.max_accel - self.brake * self.max_decel
        self.speed_cmd = clip(self.speed_cmd + accel * self.dt, 0.0, self.max_speed)
        # don't let the command run away from what the car actually achieves
        self.speed_cmd = clip(self.speed_cmd,
                              self.speed - self.track_band, self.speed + self.track_band)

        cmd = Twist()
        cmd.linear.x = self.speed_cmd
        if self.speed_cmd > 1e-3:
            cmd.angular.z = self.speed_cmd * math.tan(self.steer) / self.wheelbase
        self.cmd_pub.publish(cmd)


def main(args=None):
    rclpy.init(args=args)
    node = ActuatorToTwist()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
