import math

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float64, String


def clip(v, lo, hi):
    return max(lo, min(hi, v))


class ControlNode(Node):
    """Turns the planner's /cmd_vel target into actuator commands.

    Steering comes straight from the planner's geometry. Speed is closed-loop:
    a PID on (target speed - measured speed) whose output is split into throttle
    (positive effort) and brake (negative effort). On AS Emergency it commands
    full brake and zero throttle. Outputs are clean, hardware-agnostic topics
    that the CAN adapter packs into VCU frames.
    """

    def __init__(self):
        super().__init__("fsd_control")

        self.declare_parameter("cmd_topic", "/cmd_vel")
        self.declare_parameter("odom_topic", "/odometry/filtered")
        self.declare_parameter("state_topic", "/as/state")
        self.declare_parameter("wheelbase", 1.58)
        self.declare_parameter("max_steer_deg", 28.0)
        self.declare_parameter("control_rate", 50.0)
        self.declare_parameter("kp", 0.45)
        self.declare_parameter("ki", 0.20)
        self.declare_parameter("kd", 0.0)
        self.declare_parameter("integral_limit", 2.0)
        self.declare_parameter("brake_deadband", 0.05)
        self.declare_parameter("max_throttle", 1.0)
        self.declare_parameter("max_brake", 1.0)
        self.declare_parameter("standstill_brake", 0.3)
        self.declare_parameter("emergency_state", "AS Emergency")
        self.declare_parameter("cmd_timeout", 0.5)
        # +1.0 or -1.0: flip if the actuator turns the wheels the wrong way.
        # TODO: confirm the sign on the bench (a wrong sign drives off course).
        self.declare_parameter("steer_sign", 1.0)
        self.declare_parameter("max_steer_rate", 8.0)   # rad/s slew limit
        self.declare_parameter("odom_timeout", 0.3)     # brake if odom goes stale

        self.wheelbase = float(self.get_parameter("wheelbase").value)
        self.max_steer = math.radians(float(self.get_parameter("max_steer_deg").value))
        self.rate = float(self.get_parameter("control_rate").value)
        self.dt = 1.0 / self.rate
        self.kp = float(self.get_parameter("kp").value)
        self.ki = float(self.get_parameter("ki").value)
        self.kd = float(self.get_parameter("kd").value)
        self.integral_limit = float(self.get_parameter("integral_limit").value)
        self.brake_deadband = float(self.get_parameter("brake_deadband").value)
        self.max_throttle = float(self.get_parameter("max_throttle").value)
        self.max_brake = float(self.get_parameter("max_brake").value)
        self.standstill_brake = float(self.get_parameter("standstill_brake").value)
        self.emergency_state = self.get_parameter("emergency_state").value
        self.cmd_timeout = float(self.get_parameter("cmd_timeout").value)
        self.steer_sign = float(self.get_parameter("steer_sign").value)
        self.max_steer_rate = float(self.get_parameter("max_steer_rate").value)
        self.odom_timeout = float(self.get_parameter("odom_timeout").value)

        self.target_v = 0.0
        self.target_w = 0.0
        self.speed = 0.0
        self.state = ""
        self.estop = False
        self.integral = 0.0
        self.prev_speed = 0.0
        self.last_steer = 0.0
        self.last_cmd = None
        self.last_odom = None

        self.create_subscription(
            Twist, self.get_parameter("cmd_topic").value, self.on_cmd, 10)
        self.create_subscription(
            Odometry, self.get_parameter("odom_topic").value, self.on_odom, 20)
        self.create_subscription(
            String, self.get_parameter("state_topic").value, self.on_state, 10)
        # Hardware/VCU emergency latches a full brake independently of /as/state.
        self.create_subscription(Bool, "/as/emergency", self.on_emergency, 10)

        self.steer_pub = self.create_publisher(Float64, "/actuator/steering_angle", 10)
        self.throttle_pub = self.create_publisher(Float64, "/actuator/throttle", 10)
        self.brake_pub = self.create_publisher(Float64, "/actuator/brake", 10)

        self.create_timer(self.dt, self.control_step)
        self.get_logger().info("fsd_control up (steering + speed PID -> /actuator/*).")

    def on_cmd(self, msg):
        self.target_v = msg.linear.x
        self.target_w = msg.angular.z
        self.last_cmd = self._now()

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_odom(self, msg):
        self.speed = msg.twist.twist.linear.x
        self.last_odom = self._now()

    def on_state(self, msg):
        self.state = msg.data

    def on_emergency(self, msg):
        if msg.data:
            self.estop = True   # latched; cleared only by restart

    def steering_angle(self):
        if abs(self.target_v) > 0.1:
            steer = self.steer_sign * math.atan2(
                self.wheelbase * self.target_w, abs(self.target_v))
            steer = clip(steer, -self.max_steer, self.max_steer)
        else:
            steer = self.last_steer   # hold while stopped/braking
        # slew-rate limit so a jump in /cmd_vel cannot snap the rack
        max_step = self.max_steer_rate * self.dt
        steer = clip(steer, self.last_steer - max_step, self.last_steer + max_step)
        self.last_steer = steer
        return steer

    def speed_effort(self):
        err = self.target_v - self.speed
        self.integral = clip(self.integral + err * self.dt,
                             -self.integral_limit, self.integral_limit)
        # derivative-on-measurement (not on error) so a /cmd_vel step in target_v
        # does not produce a derivative kick when kd is tuned non-zero
        deriv = -(self.speed - self.prev_speed) / self.dt
        self.prev_speed = self.speed
        return self.kp * err + self.ki * self.integral + self.kd * deriv

    def control_step(self):
        steer = self.steering_angle()
        now = self._now()
        stale = self.last_cmd is None or (now - self.last_cmd) > self.cmd_timeout
        # never-arrived counts as stale too: no speed feedback -> don't drive
        odom_stale = self.last_odom is None or (now - self.last_odom) > self.odom_timeout

        if self.estop or self.state == self.emergency_state or stale or odom_stale:
            throttle, brake = 0.0, self.max_brake
            self.integral = 0.0
            if stale and self.last_cmd is not None:
                self.get_logger().warn(
                    "No /cmd_vel within %.2fs - braking." % self.cmd_timeout,
                    throttle_duration_sec=2.0)
            if odom_stale:
                self.get_logger().warn(
                    "No /odometry within %.2fs - braking." % self.odom_timeout,
                    throttle_duration_sec=2.0)
        elif self.target_v <= 0.05 and self.speed < 0.3:
            throttle, brake = 0.0, self.standstill_brake
            self.integral = 0.0
        else:
            effort = self.speed_effort()
            if effort >= 0.0:
                throttle, brake = clip(effort, 0.0, self.max_throttle), 0.0
            else:
                demand = -effort
                throttle = 0.0
                brake = clip(demand, 0.0, self.max_brake) if demand > self.brake_deadband else 0.0

        self.steer_pub.publish(Float64(data=float(steer)))
        self.throttle_pub.publish(Float64(data=float(throttle)))
        self.brake_pub.publish(Float64(data=float(brake)))


def main(args=None):
    rclpy.init(args=args)
    node = ControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
