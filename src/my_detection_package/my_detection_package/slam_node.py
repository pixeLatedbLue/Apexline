import math
from collections import deque
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy
from nav_msgs.msg import Odometry
from std_msgs.msg import Bool

from my_custom_msgs.msg import Cone, ConeArray


def _yaw(q):
    return np.arctan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class SlamNode(Node):
    """Accumulate detected cones into a stable map using the fused pose.

    Robustness measures for real (noisy) detections:
      - detections associate to the nearest existing map point within
        assoc_radius regardless of class, and each cone's colour is a running
        majority vote of its detections. (Class-gated association stacked a
        separate map point per colour whenever YOLO flickered a cone's class,
        which dominated the duplicate count; proximity association + voting
        collapses those, and is safe because real blue/yellow are ~3-4 m apart
        vs a 1.75 m assoc_radius.);
      - only cones detected within map_max_range are accumulated: beyond that,
        the ground-projection range error is large enough that a single real
        cone smears into several map points (> assoc_radius apart) that never
        merge, inflating the map with duplicate "ghost" cones. Detections
        farther out still reach the live planner on /cones, they just don't
        become permanent map points until the car is close enough to place
        them accurately;
      - a cone is only published once it has >= min_hits detections (a single
        spurious detection does not become a map cone);
      - the map size is capped, dropping the least-supported unconfirmed points,
        so a long run cannot grow memory/CPU without bound.

    Loop-closure / drift correction:
      Wheel odometry drifts, so without correction the same physical cone gets
      re-mapped a lap later at a shifted pose -> a fresh duplicate row of the
      whole track every lap. Each frame we match the current detections to the
      established map (class-gated, within correction_gate) and, if their mean
      offset is a consistent, *significant* shift (>= correction_min_shift, i.e.
      real drift on re-observation rather than per-frame projection noise), drag
      the whole map by a damped translation toward the detections. Re-observed
      cones then snap onto their existing map points and merge instead of
      duplicating -- the practical effect of loop closure.

      It is translation-only and thresholded on purpose: a full rigid fit from
      the handful of cones near the car applies noisy micro-rotations to the
      entire map every frame, walking it until the map smears and explodes.
      Gating on a significant mean shift keeps lap 1 (all offsets are sub-metre
      noise) perfectly still and only fires on a genuine loop-closure offset.
      The map is dragged into the *live* odom frame (not odom into the map), so
      /map/cones stays consistent with the raw /odometry the planner localises
      against. (This corrects global translational drift; de-warping an
      accumulated-error map would need a full pose-graph optimiser.)
    """

    def __init__(self):
        super().__init__('slam_node')
        self.declare_parameter('cones_topic', '/cones')
        self.declare_parameter('odom_topic', '/odometry/filtered')
        self.declare_parameter('map_topic', '/map/cones')
        self.declare_parameter('world_frame', 'map')
        self.declare_parameter('assoc_radius', 2.0)
        self.declare_parameter('min_hits', 3)
        self.declare_parameter('max_points', 1000)
        self.declare_parameter('map_max_range', 10.0)
        # drift correction (loop closure). OFF by default: the planner now closes
        # the map after a single mapping lap and freezes it (mapping_done), so
        # there is no cross-lap re-observation for loop closure to dedup, and
        # within one lap the odom drift is small. Leaving it off keeps mapped
        # cones stationary (they only settle via the running average) instead of
        # being dragged by the global correction. Still available (validate_loop_
        # closure passes 2.7x->1.1x) for multi-lap mapping without the freeze.
        self.declare_parameter('enable_loop_closure', False)
        self.declare_parameter('correction_gate', 3.0)
        self.declare_parameter('correction_min_matches', 5)
        self.declare_parameter('correction_min_shift', 0.5)
        self.declare_parameter('correction_damping', 0.5)
        self.declare_parameter('correction_min_map', 30)

        self.world_frame = self.get_parameter('world_frame').value
        self.assoc = float(self.get_parameter('assoc_radius').value)
        self.min_hits = int(self.get_parameter('min_hits').value)
        self.max_points = int(self.get_parameter('max_points').value)
        self.map_max_range = float(self.get_parameter('map_max_range').value)
        self.loop_closure = bool(self.get_parameter('enable_loop_closure').value)
        self.corr_gate = float(self.get_parameter('correction_gate').value)
        self.corr_min_matches = int(self.get_parameter('correction_min_matches').value)
        self.corr_min_shift = float(self.get_parameter('correction_min_shift').value)
        self.corr_damping = float(self.get_parameter('correction_damping').value)
        self.corr_min_map = int(self.get_parameter('correction_min_map').value)
        self.declare_parameter('mapping_done_topic', '/planning/mapping_done')
        self.pose = (0.0, 0.0, 0.0)
        self.pose_hist = deque()
        self.pts = []
        self.hits = []
        self.votes = []
        # once the planner has closed the map (mapping lap done, switching to
        # race) it publishes mapping_done=True; we then FREEZE the map -- no more
        # additions or drift correction -- so it stays a clean, stationary
        # reference for the whole race instead of accumulating race-lap
        # re-observations (and their duplicates) and visibly creeping.
        self.frozen = False

        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 self._odom_cb, 20)
        self.create_subscription(ConeArray, self.get_parameter('cones_topic').value,
                                 self._cones_cb, 10)
        self.create_subscription(
            Bool, self.get_parameter('mapping_done_topic').value, self._mapping_done_cb,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.pub = self.create_publisher(ConeArray,
                                         self.get_parameter('map_topic').value, 10)

    def _odom_cb(self, msg):
        p = msg.pose.pose
        self.pose = (p.position.x, p.position.y, _yaw(p.orientation))
        # Keep a short history so a detection can be projected with the pose the car
        # actually had when the IMAGE was taken. Using the latest pose instead puts
        # every cone (speed x pipeline latency) too far ahead -- MEASURED as a
        # systematic +0.58 m range bias in the map, dwarfing every other error term.
        t = msg.header.stamp.sec + msg.header.stamp.nanosec * 1e-9
        self.pose_hist.append((t, p.position.x, p.position.y, _yaw(p.orientation)))
        while len(self.pose_hist) > 400:
            self.pose_hist.popleft()

    def _pose_at(self, stamp):
        """Pose at `stamp`, linearly interpolated from the odometry history.

        Falls back to the latest pose when the stamp is outside the buffer (start-up,
        or a clock that has not caught up yet).
        """
        t = stamp.sec + stamp.nanosec * 1e-9
        hist = self.pose_hist
        if not hist or t <= hist[0][0]:
            return self.pose
        if t >= hist[-1][0]:
            return self.pose
        lo, hi = 0, len(hist) - 1
        while hi - lo > 1:                       # binary search the bracketing pair
            mid = (lo + hi) // 2
            if hist[mid][0] <= t:
                lo = mid
            else:
                hi = mid
        t0, x0, y0, th0 = hist[lo]
        t1, x1, y1, th1 = hist[hi]
        span = t1 - t0
        a = 0.0 if span <= 0.0 else (t - t0) / span
        dth = math.atan2(math.sin(th1 - th0), math.cos(th1 - th0))
        return (x0 + a * (x1 - x0), y0 + a * (y1 - y0), th0 + a * dth)

    def _mapping_done_cb(self, msg):
        if msg.data and not self.frozen:
            self.frozen = True
            self.get_logger().info(
                'map frozen (%d cones) -- mapping lap complete' % len(self.pts))
        elif not msg.data and self.frozen:
            self.frozen = False   # RESET re-opens mapping

    def _majority(self, j):
        v = self.votes[j]
        return max(v, key=v.get)

    def _add(self, world, cls):
        if self.pts:
            arr = np.asarray(self.pts)
            dists = np.linalg.norm(arr - world, axis=1)
            best_j, best_d = None, self.assoc
            for j in range(len(arr)):
                # proximity association (NOT class-gated): merge into the nearest
                # map point within assoc regardless of class, and let the
                # per-cone majority vote decide the colour. Class-gating stacked
                # a separate map point per colour whenever YOLO flickered a
                # cone's class frame-to-frame (blue<->yellow at conf 0.08),
                # which was the dominant source of duplicate map cones. Safe
                # because real blue/yellow boundaries are ~3-4 m apart while
                # assoc is 1.75 m, so distinct cones still never merge.
                if dists[j] <= best_d:
                    best_d, best_j = dists[j], j
            if best_j is not None:
                n = self.hits[best_j]
                self.pts[best_j] = (arr[best_j] * n + world) / (n + 1)
                self.hits[best_j] = n + 1
                self.votes[best_j][cls] = self.votes[best_j].get(cls, 0) + 1
                return
        self.pts.append(np.asarray(world, float))
        self.hits.append(1)
        self.votes.append({cls: 1})
        self._enforce_cap()

    def _enforce_cap(self):
        if len(self.pts) <= self.max_points:
            return
        # drop the least-supported (likely spurious) points first
        order = np.argsort(self.hits)
        keep = set(order[len(self.pts) - self.max_points:].tolist())
        self.pts = [self.pts[i] for i in sorted(keep)]
        self.hits = [self.hits[i] for i in sorted(keep)]
        self.votes = [self.votes[i] for i in sorted(keep)]

    def _correct_drift(self, det, cls):
        """Drag the map to align with the current detections (loop closure).

        Translation-only, and only when re-observations show a consistent,
        significant shift -- see the class docstring for why.
        """
        if not self.loop_closure:
            return
        if len(self.pts) < self.corr_min_map or len(det) == 0:
            return
        arr = np.asarray(self.pts)
        offsets = []
        for p, cl in zip(det, cls):
            dists = np.linalg.norm(arr - p, axis=1)
            best_j, best_d = None, self.corr_gate
            for j in range(len(arr)):
                # match only established, same-class map points
                if self.hits[j] >= self.min_hits and self._majority(j) == cl \
                        and dists[j] < best_d:
                    best_d, best_j = dists[j], j
            if best_j is not None:
                offsets.append(p - arr[best_j])   # where we see it minus the map
        if len(offsets) < self.corr_min_matches:
            return
        # component-wise MEDIAN, not mean: when drift ~ cone spacing a detection
        # can associate to an adjacent cone, injecting large outlier offsets. The
        # mean is dragged by those (it fires spuriously even with no drift); the
        # median ignores them and only reflects a genuine consistent shift.
        shift = np.median(offsets, axis=0)
        # and only move on a significant shift (real drift), not sub-threshold
        # projection noise.
        if np.linalg.norm(shift) < self.corr_min_shift:
            return
        step = self.corr_damping * shift
        for i in range(len(self.pts)):
            self.pts[i] = self.pts[i] + step

    def _cones_cb(self, msg):
        if self.frozen:
            # map is closed: keep publishing the static map, ignore new detections
            self._publish(msg.header.stamp)
            return
        x, y, th = self._pose_at(msg.header.stamp)
        c, s = np.cos(th), np.sin(th)
        det, cls = [], []
        for cone in msg.cones:
            # gate on the detection's range from the car (base_link coords),
            # not its world position: far detections are too noisy to map.
            if np.hypot(cone.x, cone.y) > self.map_max_range:
                continue
            det.append(np.array([x + c * cone.x - s * cone.y,
                                 y + s * cone.x + c * cone.y]))
            cls.append(cone.classification)
        # re-align the map to the live frame before accumulating, so re-observed
        # cones merge onto their existing points instead of forming a new lap.
        self._correct_drift(det, cls)
        for p, cl in zip(det, cls):
            self._add(p, cl)
        self._publish(msg.header.stamp)

    def _publish(self, stamp):
        out = ConeArray()
        out.header.stamp = stamp
        out.header.frame_id = self.world_frame
        for p, hit, v in zip(self.pts, self.hits, self.votes):
            if hit < self.min_hits:
                continue
            cone = Cone()
            cone.x, cone.y, cone.z = float(p[0]), float(p[1]), 0.0
            cone.classification = max(v, key=v.get)
            out.cones.append(cone)
        self.pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = SlamNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
