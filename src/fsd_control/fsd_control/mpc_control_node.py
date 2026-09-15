"""MPC path-tracking control node.

A drop-in alternative to control_node: instead of the kinematic steering law +
speed PID, it runs the LTV-MPC (fsd_control/core) to track the planner's
/planning/path, and emits the same /actuator/* interface, so the rest of the
stack (actuator_to_twist in sim, can_adapter on the car) is unchanged.

  /planning/path + /odometry/* + /as/state  ->  MPC  ->  /actuator/{steering_angle,throttle,brake}

The vehicle-dynamics parameters and the harness-tuned MPC weights are ROS
parameters, so a tune found offline drops straight in with no code change.
"""

import math

import numpy as np
import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Bool, Float64, String

from fsd_control.core.vehicle_dynamics import BicycleParams
from fsd_control.core.mpc import MpcController, MpcWeights, build_reference


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def clip(v, lo, hi):
    return max(lo, min(hi, v))


class MpcControlNode(Node):
    def __init__(self):
        super().__init__("mpc_control")
        try:
            import osqp  # noqa: F401  (the MPC solves its QP with OSQP directly)
        except ImportError:
            self.get_logger().fatal("osqp not installed - the MPC needs: pip install osqp scipy")
            raise

        # ── topics / loop ──
        self.declare_parameter("path_topic", "/planning/path")
        self.declare_parameter("odom_topic", "/odometry/filtered")
        self.declare_parameter("state_topic", "/as/state")
        self.declare_parameter("driving_state", "AS Driving")
        self.declare_parameter("control_rate", 20.0)
        self.declare_parameter("horizon", 20)
        self.declare_parameter("path_timeout", 0.5)
        self.declare_parameter("odom_timeout", 0.3)   # brake if odometry goes stale
        self.declare_parameter("standstill_brake", 0.3)
        self.declare_parameter("max_speed", 12.0)
        self.declare_parameter("min_speed", 1.0)
        # cap while tracking the body-frame explore path (mapping lap): sparse
        # cones -> drive cautiously, like the planner's explore_speed
        self.declare_parameter("explore_speed", 3.0)
        # ── vehicle dynamics (FS estimates; override per measurement) ──
        self.declare_parameter("mass", 230.0)
        self.declare_parameter("lf", 0.80)
        self.declare_parameter("lr", 0.78)
        self.declare_parameter("Iz", 130.0)
        self.declare_parameter("Cf", 50000.0)
        self.declare_parameter("Cr", 55000.0)
        self.declare_parameter("mu", 1.5)
        self.declare_parameter("max_accel", 4.0)
        self.declare_parameter("max_decel", 8.0)
        self.declare_parameter("max_steer_rad", 0.49)
        self.declare_parameter("max_steer_rate", 4.0)
        # ── MPC weights (paste the harness tune here) ──
        self.declare_parameter("q_pos", 2.0)
        self.declare_parameter("q_yaw", 1.0)
        self.declare_parameter("q_v", 0.5)
        self.declare_parameter("r_accel", 0.01)
        self.declare_parameter("r_steer", 0.3)
        self.declare_parameter("rd_accel", 0.01)
        self.declare_parameter("rd_steer", 8.0)
        self.declare_parameter("terminal_scale", 10.0)

        gp = self.get_parameter
        self.params = BicycleParams(
            m=float(gp("mass").value), lf=float(gp("lf").value), lr=float(gp("lr").value),
            Iz=float(gp("Iz").value), Cf=float(gp("Cf").value), Cr=float(gp("Cr").value),
            mu=float(gp("mu").value), max_accel=float(gp("max_accel").value),
            max_decel=float(gp("max_decel").value),
            max_steer=float(gp("max_steer_rad").value),
            max_steer_rate=float(gp("max_steer_rate").value))
        weights = MpcWeights(
            q_pos=float(gp("q_pos").value), q_yaw=float(gp("q_yaw").value),
            q_v=float(gp("q_v").value), r_accel=float(gp("r_accel").value),
            r_steer=float(gp("r_steer").value), rd_accel=float(gp("rd_accel").value),
            rd_steer=float(gp("rd_steer").value),
            terminal_scale=float(gp("terminal_scale").value))
        self.rate = float(gp("control_rate").value)
        self.dt = 1.0 / self.rate
        self.mpc = MpcController(params=self.params, horizon=int(gp("horizon").value),
                                 dt=self.dt, weights=weights)
        self.driving_state = gp("driving_state").value
        self.path_timeout = float(gp("path_timeout").value)
        self.odom_timeout = float(gp("odom_timeout").value)
        self.standstill_brake = float(gp("standstill_brake").value)
        self.max_speed = float(gp("max_speed").value)
        self.min_speed = float(gp("min_speed").value)
        self.explore_speed = float(gp("explore_speed").value)
        self.max_steer = self.params.max_steer
        self.max_accel = self.params.max_accel
        self.max_decel = self.params.max_decel

        self.path = None
        self.path_frame = ""
        self.last_path = None
        self.last_odom = None
        self.pose = (0.0, 0.0, 0.0)
        self.speed = 0.0
        self.state = ""
        self.estop = False
        self.u_prev = np.array([0.0, 0.0])
        self.last_steer = 0.0

        self.create_subscription(Path, gp("path_topic").value, self.on_path, 1)
        self.create_subscription(Odometry, gp("odom_topic").value, self.on_odom, 20)
        self.create_subscription(String, gp("state_topic").value, self.on_state, 10)
        self.create_subscription(Bool, "/as/emergency", self.on_emergency, 10)

        self.steer_pub = self.create_publisher(Float64, "/actuator/steering_angle", 10)
        self.throttle_pub = self.create_publisher(Float64, "/actuator/throttle", 10)
        self.brake_pub = self.create_publisher(Float64, "/actuator/brake", 10)

        self.create_timer(self.dt, self.control_step)
        self.get_logger().info("mpc_control up (MPC path tracking -> /actuator/*).")

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_path(self, msg):
        self.path = np.array([[p.pose.position.x, p.pose.position.y]
                              for p in msg.poses], float)
        self.path_frame = msg.header.frame_id
        self.last_path = self._now()

    def on_odom(self, msg):
        p = msg.pose.pose.position
        self.pose = (p.x, p.y, yaw_from_quat(msg.pose.pose.orientation))
        v = msg.twist.twist.linear
        self.speed = math.hypot(v.x, v.y)
        self.last_odom = self._now()

    def on_state(self, msg):
        self.state = msg.data

    def on_emergency(self, msg):
        if msg.data:
            self.estop = True   # latched

    def _speed_cap(self, path, closed):
        # cornering grip limit per point (the MPC's accel limits handle the rest)
        if closed:
            # periodic differences so curvature is right at the start/finish seam
            ahead = np.roll(path, -1, axis=0)
            behind = np.roll(path, 1, axis=0)
            d1 = (ahead - behind) / 2.0
            d2 = ahead - 2.0 * path + behind
        else:
            d1 = np.gradient(path, axis=0)
            d2 = np.gradient(d1, axis=0)
        kappa = np.abs(d1[:, 0] * d2[:, 1] - d1[:, 1] * d2[:, 0]) / \
            (d1[:, 0] ** 2 + d1[:, 1] ** 2 + 1e-9) ** 1.5
        v = np.sqrt(self.params.mu * self.params.g / np.maximum(kappa, 1e-4))
        return np.clip(v, self.min_speed, self.max_speed)

    def _publish(self, steer, throttle, brake):
        self.last_steer = steer
        self.steer_pub.publish(Float64(data=float(steer)))
        self.throttle_pub.publish(Float64(data=float(throttle)))
        self.brake_pub.publish(Float64(data=float(brake)))

    def control_step(self):
        now = self._now()
        stale = self.path is None or self.last_path is None \
            or (now - self.last_path) > self.path_timeout
        odom_stale = self.last_odom is None \
            or (now - self.last_odom) > self.odom_timeout
        if self.estop:
            self._publish(self.last_steer, 0.0, 1.0)
            return
        if odom_stale:
            # frozen/absent pose: do not track a path blind - full brake
            self._publish(self.last_steer, 0.0, 1.0)
            self.get_logger().warn("No odometry within %.2fs - braking." % self.odom_timeout,
                                   throttle_duration_sec=2.0)
            return
        if self.state != self.driving_state or stale or len(self.path) < 3:
            self._publish(self.last_steer, 0.0, self.standstill_brake)
            return

        if self.path_frame == "base_link":
            pose, closed = (0.0, 0.0, 0.0), False   # local explore path, body frame
        else:
            pose, closed = self.pose, True           # global raceline

        vcap = self._speed_cap(self.path, closed)
        if not closed:
            # mapping lap on the short local path: keep the cautious explore pace
            vcap = np.minimum(vcap, self.explore_speed)
        ref = build_reference(self.path, vcap, pose, self.mpc.horizon, self.dt, closed=closed)
        state = np.array([pose[0], pose[1], pose[2], self.speed])
        try:
            u0, _ = self.mpc.solve(state, ref, self.u_prev, v_cap=ref[:, 3])
        except Exception as exc:
            self.get_logger().warn("MPC solve failed: %s - braking." % exc,
                                   throttle_duration_sec=2.0)
            u0 = None
        if u0 is None:
            # solver failure at speed most likely means "can't satisfy the
            # constraints" (hot corner) -> brake hard, don't limp at 30%
            self._publish(self.last_steer, 0.0, 1.0)
            return

        self.u_prev = u0
        accel, steer = float(u0[0]), float(u0[1])
        steer = clip(steer, -self.max_steer, self.max_steer)
        throttle = clip(accel / self.max_accel, 0.0, 1.0) if accel >= 0.0 else 0.0
        brake = clip(-accel / self.max_decel, 0.0, 1.0) if accel < 0.0 else 0.0
        self._publish(steer, throttle, brake)


def main(args=None):
    rclpy.init(args=args)
    node = MpcControlNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
