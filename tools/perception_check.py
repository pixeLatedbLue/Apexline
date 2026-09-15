#!/usr/bin/env python3
"""Scores the perception map against the simulator's ground-truth cones.

Answers one question: does what the car *thinks* is on the track overlap what is
actually on the track?

Metrics
-------
  recall     — ground-truth cones the car found (within `match_radius`)
  precision  — mapped cones that correspond to a real cone (the rest are ghosts)
  position   — distance from each matched cone to its true position
  colour     — share of matched cones classified with the right colour
  duplicates — real cones claimed by more than one map entry (double-mapping)

Matching is mutual-nearest and greedy by distance, so one map cone claims at most
one ground-truth cone: without that, a cluster of ghosts around one real cone would
score as perfect recall.

Ground truth arrives on latched /ground_truth/cones/{blue,yellow,orange} from
track_monitor, so the sim must be launched with validation:=true (the default).

    ros2 run ... or:  python3 tools/perception_check.py --duration 180
"""

from __future__ import annotations

import argparse
import json
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from geometry_msgs.msg import PoseArray
from nav_msgs.msg import Odometry

from rclpy.time import Time as RclTime
from tf2_ros import Buffer, TransformListener, TransformException

from my_custom_msgs.msg import ConeArray

COLORS = ("blue", "yellow", "orange")
CLS_NAME = {0: "unknown", 1: "blue", 2: "yellow"}


class PerceptionCheck(Node):
    def __init__(self, duration, match_radius, out_path, calibrate=False,
                 optical_frame="camera_link_optical"):
        super().__init__("perception_check")
        self.calibrate = calibrate
        self.optical_frame = optical_frame
        self.match_radius = float(match_radius)
        self.out_path = out_path
        self.truth = {}                  # colour -> Nx2
        self.map_cones = []              # [(x, y, cls)]
        self.frame_stats = []            # per-frame /cones error, vs the car pose
        self.range_err = []              # signed: detected range - true range
        self.bearing_err = []            # signed bearing error [rad]
        self.range_at = []               # true range of each sample
        self.lat_err = []                # signed cross-range error [m]
        self.pose = None
        self.pose_hist = []
        self.stamp_age = []

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        for c in COLORS:
            self.create_subscription(
                PoseArray, "/ground_truth/cones/" + c,
                lambda m, col=c: self._on_truth(col, m), latched)
        self.create_subscription(ConeArray, "/map/cones", self._on_map, 10)
        self.create_subscription(ConeArray, "/cones", self._on_frame, 10)
        self.create_subscription(Odometry, "/odometry/wheels", self._on_odom, 20)
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        self.create_timer(duration, self.report)

    # ── inputs ────────────────────────────────────────────────────────────
    def _on_truth(self, colour, msg):
        self.truth[colour] = np.array([[p.position.x, p.position.y]
                                       for p in msg.poses], float)

    def _on_map(self, msg):
        self.map_cones = [(c.x, c.y, int(c.classification)) for c in msg.cones]

    def _on_odom(self, msg):
        p = msg.pose.pose.position
        q = msg.pose.pose.orientation
        yaw = math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))
        self.pose = (p.x, p.y, yaw)
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.pose_hist.append((t, p.x, p.y, yaw))
        while len(self.pose_hist) > 400:
            self.pose_hist.pop(0)

    def _pose_at(self, stamp):
        """Interpolate the pose to a detection's own timestamp -- measuring with the
        LATEST pose would report the pipeline's latency as a perception error."""
        t = stamp.sec + stamp.nanosec * 1e-9
        h = self.pose_hist
        if not h or t <= h[0][0] or t >= h[-1][0]:
            return self.pose
        lo, hi = 0, len(h) - 1
        while hi - lo > 1:
            mid = (lo + hi) // 2
            if h[mid][0] <= t:
                lo = mid
            else:
                hi = mid
        t0, x0, y0, th0 = h[lo]
        t1, x1, y1, th1 = h[hi]
        a = 0.0 if t1 <= t0 else (t - t0) / (t1 - t0)
        dth = math.atan2(math.sin(th1 - th0), math.cos(th1 - th0))
        return (x0 + a * (x1 - x0), y0 + a * (y1 - y0), th0 + a * dth)

    def _on_frame(self, msg):
        """Per-frame detections are in base_link; project them into the world with
        the current pose so they can be compared against the same ground truth."""
        if self.pose is None or not self.truth:
            return
        px, py, yaw = self._pose_at(msg.header.stamp)
        c, s = math.cos(yaw), math.sin(yaw)
        if self.pose_hist:
            self.stamp_age.append(self.pose_hist[-1][0]
                                  - (msg.header.stamp.sec
                                     + msg.header.stamp.nanosec * 1e-9))
        allt = self._all_truth()
        if allt is None or len(allt) == 0:
            return
        for cone in msg.cones:
            wx = px + c * cone.x - s * cone.y
            wy = py + s * cone.x + c * cone.y
            dv = allt - np.array([wx, wy])
            dist = np.linalg.norm(dv, axis=1)
            j = int(np.argmin(dist))
            if dist[j] > 2.0:            # unmatched: a ghost, not a position error
                continue
            self.frame_stats.append(float(dist[j]))
            # Decompose against the TRUE cone as seen from the car: is the detection
            # too near/far (range bias, i.e. a ground-projection error) or rotated
            # (bearing bias, i.e. extrinsics or pose latency)?
            tx, ty = allt[j]
            r_true = math.hypot(tx - px, ty - py)
            r_det = math.hypot(wx - px, wy - py)
            b_true = math.atan2(ty - py, tx - px)
            b_det = math.atan2(wy - py, wx - px)
            db = math.atan2(math.sin(b_det - b_true), math.cos(b_det - b_true))
            self.range_err.append(r_det - r_true)
            # lateral (cross-range) error at the true range
            self.lat_err.append(r_true * math.sin(db))
            self.bearing_err.append(db)
            self.range_at.append(r_true)

    def _all_truth(self):
        arrs = [a for a in self.truth.values() if len(a)]
        return np.vstack(arrs) if arrs else None

    # ── scoring ───────────────────────────────────────────────────────────
    def _match(self, mapped, truth_xy, truth_col):
        """Greedy mutual-nearest matching, closest pairs first."""
        pairs = []
        if not len(mapped) or not len(truth_xy):
            return pairs, set(), set(range(len(truth_xy)))
        mxy = np.array([[m[0], m[1]] for m in mapped], float)
        d = np.linalg.norm(mxy[:, None, :] - truth_xy[None, :, :], axis=2)
        order = np.dstack(np.unravel_index(np.argsort(d, axis=None), d.shape))[0]
        used_m, used_t = set(), set()
        for mi, ti in order:
            mi, ti = int(mi), int(ti)
            if d[mi, ti] > self.match_radius:
                break
            if mi in used_m or ti in used_t:
                continue
            used_m.add(mi)
            used_t.add(ti)
            pairs.append((mi, ti, float(d[mi, ti])))
        missed = set(range(len(truth_xy))) - used_t
        ghosts = set(range(len(mapped))) - used_m
        return pairs, ghosts, missed

    def _camera_height_from_tf(self):
        for frame in (self.optical_frame, "camera_link"):
            try:
                tf = self.tf_buffer.lookup_transform("base_link", frame, RclTime())
                return float(tf.transform.translation.z), frame
            except TransformException:
                continue
        return None, None

    def _calibration_report(self):
        """Turn the measured bias into the extrinsic that would explain it.

        range error vs range is fitted as  err = a + b * range:
          b  is a SCALE error -- ground-plane range is proportional to camera
             height, so b is the fractional height error directly;
          a  is a constant offset -- a projection reference-point error (the cone
             radius correction) or a small pitch error;
          mean bearing error is a camera YAW misalignment, in degrees, as-is;
          mean lateral error is a camera Y offset error.
        """
        r = np.array(self.range_at)
        e = np.array(self.range_err)
        b_deg = np.degrees(np.array(self.bearing_err))
        lat = np.array(self.lat_err)
        # fit only where association is reliable; beyond ~12 m a mis-matched cone
        # clips the error toward zero and flattens the slope
        m = r < 12.0
        if m.sum() < 100:
            m = np.ones_like(r, dtype=bool)
        A = np.vstack([np.ones(m.sum()), r[m]]).T
        a, slope = np.linalg.lstsq(A, e[m], rcond=None)[0]

        print("", flush=True)
        print("CALIBRATION (what the residual implies about the mount)", flush=True)
        print("  range err = %+.3f m %+.4f * range      (fitted below 12 m, n=%d)"
              % (a, slope, int(m.sum())), flush=True)
        h, frame = self._camera_height_from_tf()
        if h is not None:
            # detected = true * (h_assumed / h_true)  =>  h_true = h_assumed/(1+slope)
            implied = h / (1.0 + slope)
            print("  camera height : %.4f m from TF (%s) -> implied %.4f m  (%+.2f%%)"
                  % (h, frame, implied, 100.0 * slope), flush=True)
            if abs(slope) < 0.01:
                print("                  within 1%% -- consistent with detector bias, "
                      "not a mount error", flush=True)
        else:
            print("  camera height : no TF available; scale error is %+.2f%%"
                  % (100.0 * slope), flush=True)
        print("  camera yaw    : %+.3f deg misalignment (sd %.3f)"
              % (b_deg.mean(), b_deg.std()), flush=True)
        print("  camera y      : %+.3f m lateral offset error" % lat.mean(), flush=True)
        print("  constant range: %+.3f m  (projection reference point / pitch)"
              % a, flush=True)
        verdict = []
        if abs(slope) >= 0.01:
            verdict.append("height")
        if abs(b_deg.mean()) >= 0.25:
            verdict.append("yaw")
        if abs(lat.mean()) >= 0.05:
            verdict.append("y offset")
        if abs(a) >= 0.05:
            verdict.append("constant range")
        print("  VERDICT: %s" % ("extrinsics look correct"
                                 if not verdict else "check " + ", ".join(verdict)),
              flush=True)

    def report(self):
        truth_xy, truth_col = [], []
        for colour in COLORS:
            for xy in self.truth.get(colour, []):
                truth_xy.append(xy)
                truth_col.append(colour)
        truth_xy = np.array(truth_xy, float) if truth_xy else np.zeros((0, 2))

        if not len(truth_xy):
            print("NO GROUND TRUTH — launch the sim with validation:=true", flush=True)
            raise SystemExit(1)
        if not self.map_cones:
            print("NO MAP — perception published nothing on /map/cones", flush=True)
            raise SystemExit(1)

        pairs, ghosts, missed = self._match(self.map_cones, truth_xy, truth_col)
        errs = np.array([p[2] for p in pairs]) if pairs else np.zeros(0)

        # colour: only blue/yellow are boundary classes; orange are start markers
        col_ok = col_total = 0
        for mi, ti, _ in pairs:
            want = truth_col[ti]
            if want not in ("blue", "yellow"):
                continue
            col_total += 1
            if CLS_NAME.get(self.map_cones[mi][2]) == want:
                col_ok += 1

        # duplicates: map entries within match_radius of an ALREADY matched truth cone
        dup = 0
        matched_t = np.array([truth_xy[ti] for _, ti, _ in pairs]) if pairs else np.zeros((0, 2))
        for gi in ghosts:
            g = np.array(self.map_cones[gi][:2], float)
            if len(matched_t) and np.min(np.linalg.norm(matched_t - g, axis=1)) <= self.match_radius:
                dup += 1

        recall = 100.0 * len(pairs) / len(truth_xy)
        precision = 100.0 * len(pairs) / len(self.map_cones)
        result = {
            "truth_cones": int(len(truth_xy)),
            "mapped_cones": int(len(self.map_cones)),
            "matched": int(len(pairs)),
            "recall_pct": recall,
            "precision_pct": precision,
            "ghosts": int(len(ghosts)),
            "ghost_duplicates": int(dup),
            "missed": int(len(missed)),
            "pos_mean": float(errs.mean()) if len(errs) else None,
            "pos_p95": float(np.percentile(errs, 95)) if len(errs) else None,
            "pos_max": float(errs.max()) if len(errs) else None,
            "colour_ok_pct": (100.0 * col_ok / col_total) if col_total else None,
            "colour_wrong": int(col_total - col_ok),
            "frame_pos_mean": (float(np.mean(self.frame_stats))
                               if self.frame_stats else None),
            "frame_pos_p95": (float(np.percentile(self.frame_stats, 95))
                              if self.frame_stats else None),
            "frame_samples": len(self.frame_stats),
        }

        print("PERCEPTION vs GROUND TRUTH", flush=True)
        print("  truth %d cones | mapped %d | matched %d"
              % (result["truth_cones"], result["mapped_cones"], result["matched"]), flush=True)
        print("  recall     %.1f%%   (%d real cones never mapped)"
              % (recall, result["missed"]), flush=True)
        print("  precision  %.1f%%   (%d ghosts, of which %d are duplicates of a real cone)"
              % (precision, result["ghosts"], dup), flush=True)
        if len(errs):
            print("  position   mean %.3f m | p95 %.3f m | max %.3f m"
                  % (result["pos_mean"], result["pos_p95"], result["pos_max"]), flush=True)
        if col_total:
            print("  colour     %.1f%% correct (%d wrong of %d blue/yellow)"
                  % (result["colour_ok_pct"], result["colour_wrong"], col_total), flush=True)
        if self.frame_stats:
            print("  per-frame  mean %.3f m | p95 %.3f m  (%d detections, projected to world)"
                  % (result["frame_pos_mean"], result["frame_pos_p95"],
                     result["frame_samples"]), flush=True)
        if self.range_err:
            re_ = np.array(self.range_err)
            be_ = np.degrees(np.array(self.bearing_err))
            ra_ = np.array(self.range_at)
            print("  RANGE bias   %+.3f m (sd %.3f)   <- systematic if far from 0"
                  % (re_.mean(), re_.std()), flush=True)
            print("  BEARING bias %+.3f deg (sd %.3f)" % (be_.mean(), be_.std()), flush=True)
            for lo, hi in ((0, 5), (5, 10), (10, 15), (15, 25)):
                m = (ra_ >= lo) & (ra_ < hi)
                if m.sum() > 20:
                    print("    %2d-%2dm: range bias %+.3f m | bearing %+.3f deg | n=%d"
                          % (lo, hi, re_[m].mean(), be_[m].mean(), int(m.sum())), flush=True)
            result["range_bias"] = float(re_.mean())
            result["range_sd"] = float(re_.std())
            result["bearing_bias_deg"] = float(be_.mean())
        if self.calibrate and len(self.range_err) > 200:
            self._calibration_report()
        if self.stamp_age:
            ages = np.array(self.stamp_age)
            print("  pipeline latency: detections arrive %.0f ms old (p95 %.0f ms)"
                  % (1000 * ages.mean(), 1000 * np.percentile(ages, 95)), flush=True)
            result["latency_ms"] = float(1000 * ages.mean())
        if self.out_path:
            with open(self.out_path, "w") as fh:
                json.dump(result, fh, indent=2)
        raise SystemExit(0)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--duration", type=float, default=180.0)
    ap.add_argument("--match-radius", type=float, default=1.5,
                    help="a mapped cone within this distance of a real one counts as "
                         "that cone; beyond it, it is a ghost")
    ap.add_argument("--out", default="")
    ap.add_argument("--calibrate", action="store_true",
                    help="also report what the residual implies about the sensor "
                         "mount (height, yaw, lateral offset)")
    ap.add_argument("--optical-frame", default="camera_link_optical")
    args = ap.parse_args()
    rclpy.init()
    node = PerceptionCheck(args.duration, args.match_radius, args.out or None,
                           calibrate=args.calibrate,
                           optical_frame=args.optical_frame)
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, SystemExit):
        pass


if __name__ == "__main__":
    main()
