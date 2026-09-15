"""Quantitative controller evaluation: cross-track error + lap times.

Controller-agnostic - it measures the closed-loop result, so run it once with
`controller:=pid` and once with `controller:=mpc` and compare. Writes a tagged
CSV (control_metrics_<tag>.csv) you can overlay, prints a running summary, and
reports per-lap time + RMS cross-track on each lap close and at shutdown.

Cross-track is measured only against the GLOBAL raceline (race mode); the
body-frame explore path is skipped.
"""

import csv
import math
import os

import numpy as np
import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry, Path
from std_msgs.msg import Float64, String


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class ControlMetrics(Node):
    def __init__(self):
        super().__init__("control_metrics")
        self.declare_parameter("odom_topic", "/odometry/filtered")
        self.declare_parameter("path_topic", "/planning/path")
        self.declare_parameter("state_topic", "/as/state")
        self.declare_parameter("driving_state", "AS Driving")
        self.declare_parameter("tag", "run")
        self.declare_parameter("output_dir", "")
        self.declare_parameter("lap_close_radius", 5.0)
        self.declare_parameter("lap_min_distance", 30.0)
        self.declare_parameter("log_period", 3.0)

        gp = self.get_parameter
        self.driving_state = gp("driving_state").value
        self.tag = gp("tag").value
        self.lap_close_radius = float(gp("lap_close_radius").value)
        self.lap_min_distance = float(gp("lap_min_distance").value)

        self.path = None
        self.path_frame = ""
        self.speed = 0.0
        self.steer = 0.0
        self.state = ""
        # lap + accumulators
        self.start_xy = None
        self.prev_xy = None
        self.traveled = 0.0
        self.away = False
        self.lap_t0 = None
        self.lap_times = []
        self.lap_ct = []           # cross-track of the current lap
        self.all_ct = []           # cross-track over the whole run
        self.all_v = []

        out = gp("output_dir").value or os.getcwd()
        self.csv_path = os.path.join(out, "control_metrics_%s.csv" % self.tag)
        self._csv = open(self.csv_path, "w", newline="")
        self._w = csv.writer(self._csv)
        self._w.writerow(["t", "x", "y", "cross_track", "speed", "steer", "state"])

        self.create_subscription(Odometry, gp("odom_topic").value, self.on_odom, 20)
        self.create_subscription(Path, gp("path_topic").value, self.on_path, 1)
        self.create_subscription(String, gp("state_topic").value, self.on_state, 10)
        self.create_subscription(Float64, "/actuator/steering_angle", self.on_steer, 10)
        self.create_timer(float(gp("log_period").value), self._log)
        self.get_logger().info("control_metrics [%s] -> %s" % (self.tag, self.csv_path))

    def _now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def on_path(self, msg):
        self.path = np.array([[p.pose.position.x, p.pose.position.y]
                              for p in msg.poses], float) if msg.poses else None
        self.path_frame = msg.header.frame_id

    def on_state(self, msg):
        self.state = msg.data

    def on_steer(self, msg):
        self.steer = msg.data

    def _cross_track(self, xy):
        if self.path is None or len(self.path) < 2 or self.path_frame == "base_link":
            return None
        # segment-projected distance: nearest-waypoint distance has a floor of
        # half the raceline point spacing (~1 m at 240 pts / 450 m), which would
        # bury the real tracking error
        a = self.path
        b = np.roll(self.path, -1, axis=0)   # raceline is a closed loop
        ab = b - a
        ap = xy - a
        t = np.clip(np.einsum("ij,ij->i", ap, ab) /
                    (np.einsum("ij,ij->i", ab, ab) + 1e-12), 0.0, 1.0)
        proj = a + t[:, None] * ab
        return float(np.min(np.linalg.norm(proj - xy, axis=1)))

    def _lap_progress(self, xy):
        if self.start_xy is None:
            self.start_xy, self.prev_xy = xy, xy
            self.lap_t0 = self._now()
            return
        self.traveled += float(np.linalg.norm(xy - self.prev_xy))
        self.prev_xy = xy
        d = float(np.linalg.norm(xy - self.start_xy))
        if d > 2.0 * self.lap_close_radius:
            self.away = True
        if self.away and d < self.lap_close_radius and self.traveled > self.lap_min_distance:
            lap_t = self._now() - self.lap_t0
            ct = np.array(self.lap_ct) if self.lap_ct else np.array([0.0])
            self.lap_times.append(lap_t)
            self.get_logger().info(
                "[%s] LAP %d: %.2f s  rms_ct=%.3f m  max_ct=%.3f m"
                % (self.tag, len(self.lap_times), lap_t,
                   float(np.sqrt(np.mean(ct ** 2))), float(ct.max())))
            self.traveled, self.away = 0.0, False
            self.lap_t0 = self._now()
            self.lap_ct = []

    def on_odom(self, msg):
        if self.state != self.driving_state:
            return
        p = msg.pose.pose.position
        xy = np.array([p.x, p.y])
        v = msg.twist.twist.linear
        self.speed = math.hypot(v.x, v.y)
        ct = self._cross_track(xy)
        self._lap_progress(xy)
        self.all_v.append(self.speed)
        if ct is not None:
            self.lap_ct.append(ct)
            self.all_ct.append(ct)
        self._w.writerow(["%.3f" % self._now(), "%.3f" % p.x, "%.3f" % p.y,
                          "" if ct is None else "%.4f" % ct,
                          "%.3f" % self.speed, "%.4f" % self.steer, self.state])

    def _log(self):
        if not self.all_ct:
            return
        ct = np.array(self.all_ct)
        self.get_logger().info(
            "[%s] laps=%d  rms_ct=%.3f m  max_ct=%.3f m  mean_v=%.1f m/s"
            % (self.tag, len(self.lap_times), float(np.sqrt(np.mean(ct ** 2))),
               float(ct.max()), float(np.mean(self.all_v)) if self.all_v else 0.0))

    def summary(self):
        try:
            self._csv.flush()
            self._csv.close()
        except Exception:
            pass
        ct = np.array(self.all_ct) if self.all_ct else np.array([0.0])
        lt = self.lap_times
        self.get_logger().info(
            "[%s] SUMMARY: laps=%d  mean_lap=%.2f s  best_lap=%.2f s  "
            "rms_ct=%.3f m  max_ct=%.3f m  -> %s"
            % (self.tag, len(lt), (sum(lt) / len(lt)) if lt else 0.0,
               (min(lt)) if lt else 0.0, float(np.sqrt(np.mean(ct ** 2))),
               float(ct.max()), self.csv_path))


def main(args=None):
    rclpy.init(args=args)
    node = ControlMetrics()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.summary()
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
