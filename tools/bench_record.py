#!/usr/bin/env python3
"""Scores one benchmark run and writes it to JSON. Driven by tools/bench.py.

Subscribes to track_monitor's validation topics (the objective score) plus odometry
and planner status (context for interpreting it).
"""

from __future__ import annotations

import argparse
import json
import math

import rclpy
from rclpy.node import Node
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool, Float32, Int32, String


class BenchRecorder(Node):
    def __init__(self, out_path, duration):
        super().__init__("bench_record")
        self.out_path = out_path
        self.doo = 0
        self.laps = 0
        self.lap_times = []
        self.off_samples = []
        self.status = ""
        self.speeds = []
        self.origin = None
        self.distance = 0.0
        self._last_xy = None

        self.create_subscription(Int32, "/validation/cones_hit",
                                 lambda m: setattr(self, "doo", int(m.data)), 10)
        self.create_subscription(Int32, "/validation/lap_count",
                                 lambda m: setattr(self, "laps", int(m.data)), 10)
        self.create_subscription(Float32, "/validation/lap_time",
                                 lambda m: self.lap_times.append(float(m.data)), 10)
        # /validation/off_course is published ONLY when the state changes, so
        # counting messages measures transitions, not time. Hold the state and
        # sample it once per odometry message instead.
        self.off_state = False
        self.create_subscription(Bool, "/validation/off_course",
                                 lambda m: setattr(self, "off_state", bool(m.data)), 10)
        self.create_subscription(String, "/planning/status",
                                 lambda m: setattr(self, "status", m.data), 10)
        self.create_subscription(Odometry, "/odometry/wheels", self.on_odom, 20)

        self.create_timer(duration, self.finish)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        v = msg.twist.twist.linear
        speed = math.hypot(v.x, v.y)
        # >50 m/s is a physics/transport artifact, not motion -- never average it in
        if speed < 50.0:
            self.speeds.append(speed)
        # Only score off-course while the car is actually DRIVING. Acceleration
        # finishes in ~20 s and then sits stopped past the end of the lane's
        # centerline for the rest of the run, which scored 87% off-course on a
        # sprint that hit zero cones.
        if speed > 0.5:
            self.off_samples.append(self.off_state)
        if self._last_xy is not None:
            step = math.hypot(p.x - self._last_xy[0], p.y - self._last_xy[1])
            if step < 5.0:                      # ignore teleports/resets
                self.distance += step
        self._last_xy = (p.x, p.y)

    def finish(self):
        moving = [s for s in self.speeds if s > 0.5]
        result = {
            "doo": self.doo,
            "laps": self.laps,
            "best_lap": min(self.lap_times) if self.lap_times else None,
            "lap_times": self.lap_times,
            # share of samples flagged off-course by track_monitor
            "off_course_pct": (100.0 * sum(self.off_samples) / len(self.off_samples))
                              if self.off_samples else 0.0,
            "v_mean": (sum(moving) / len(moving)) if moving else 0.0,
            "v_max": max(self.speeds) if self.speeds else 0.0,
            "distance": self.distance,
            "status": self.status,
            "odom_samples": len(self.speeds),
            "validation_seen": bool(self.off_samples),
        }
        with open(self.out_path, "w") as fh:
            json.dump(result, fh, indent=2)
        raise SystemExit(0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", required=True)
    ap.add_argument("--duration", type=float, default=200.0)
    args = ap.parse_args()

    rclpy.init()
    node = BenchRecorder(args.out, args.duration)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass


if __name__ == "__main__":
    main()
