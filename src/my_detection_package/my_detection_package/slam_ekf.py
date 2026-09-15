"""Landmark SLAM with pose correction -- the estimation layer.

Modelled on the AMZ fsd_skeleton `2_estimation` architecture (a dedicated
estimation stage that produces a corrected vehicle state + a cone map), but with
a real algorithm rather than their skeleton stub.

The problem this solves: `/odometry/wheels` is dead-reckoned Ackermann odometry
that drifts several metres per lap and the drift GROWS, so feeding it straight to
the planner breaks lap detection, the frozen map, and racing. The old slam_node
mapped cones in that drifting frame and (when it tried loop closure) dragged the
whole map -- which moved cones and was unstable.

This node instead does scan-to-map matching that corrects the *pose*:

  PREDICT (every /odometry tick): integrate the raw odometry's *incremental*
    body-frame motion (which is locally accurate; only the accumulated pose
    drifts) onto the maintained estimate `self.pose`.

  CORRECT (every /cones frame): associate the current detections to the existing
    cone landmarks and solve the 2-D rigid transform that best aligns them; apply
    a damped version of it to `self.pose`. The MAP stays fixed -- only the pose
    moves -- so re-observed cones pull the estimate back onto the map (bounded,
    drift-free localisation) instead of the map smearing.

Outputs: `/map/cones` (landmarks, majority-vote colour) and `/odometry/filtered`
(the corrected pose) which the planner localises against. Freezes the map on
`/planning/mapping_done` (mapping lap complete) but keeps LOCALISING against the
frozen map, so racing stays locked to the track for the whole run.
"""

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


def _wrap(a):
    return (a + np.pi) % (2.0 * np.pi) - np.pi


def _rigid_2d(src, dst):
    """Least-squares 2-D rigid transform (R, t) with dst ~= R @ src + t."""
    mu_s = src.mean(axis=0)
    mu_d = dst.mean(axis=0)
    h = (src - mu_s).T @ (dst - mu_d)
    u, _, vt = np.linalg.svd(h)
    d = np.sign(np.linalg.det(vt.T @ u.T))
    r = vt.T @ np.array([[1.0, 0.0], [0.0, d]]) @ u.T
    t = mu_d - r @ mu_s
    return r, t


class SlamEkf(Node):
    def __init__(self):
        super().__init__('slam_node')     # keep the node name for drop-in compat
        self.declare_parameter('cones_topic', '/cones')
        self.declare_parameter('odom_topic', '/odometry/wheels')
        self.declare_parameter('map_topic', '/map/cones')
        self.declare_parameter('pose_topic', '/odometry/filtered')
        self.declare_parameter('mapping_done_topic', '/planning/mapping_done')
        self.declare_parameter('world_frame', 'odom')
        self.declare_parameter('assoc_radius', 2.0)
        self.declare_parameter('min_hits', 3)
        self.declare_parameter('max_points', 1000)
        self.declare_parameter('map_max_range', 10.0)
        # pose correction
        self.declare_parameter('correction_gate', 2.5)      # detection<->landmark match radius
        self.declare_parameter('correction_min_matches', 4)
        self.declare_parameter('correction_damping', 0.15)  # small per-frame pull -> smooth pose
        self.declare_parameter('correction_min_map', 8)

        self.assoc = float(self.get_parameter('assoc_radius').value)
        self.min_hits = int(self.get_parameter('min_hits').value)
        self.max_points = int(self.get_parameter('max_points').value)
        self.map_max_range = float(self.get_parameter('map_max_range').value)
        self.world_frame = self.get_parameter('world_frame').value
        self.corr_gate = float(self.get_parameter('correction_gate').value)
        self.corr_min_matches = int(self.get_parameter('correction_min_matches').value)
        self.corr_damping = float(self.get_parameter('correction_damping').value)
        self.corr_min_map = int(self.get_parameter('correction_min_map').value)

        # corrected pose estimate (x, y, theta) in the world frame
        self.pose = np.array([0.0, 0.0, 0.0])
        self.odom_prev = None       # last raw odom (x, y, theta) for the motion delta
        self.last_odom_msg = None
        self.pts, self.hits, self.votes = [], [], []
        self.frozen = False

        self.create_subscription(Odometry, self.get_parameter('odom_topic').value,
                                 self._odom_cb, 30)
        self.create_subscription(ConeArray, self.get_parameter('cones_topic').value,
                                 self._cones_cb, 10)
        self.create_subscription(
            Bool, self.get_parameter('mapping_done_topic').value, self._mapping_done_cb,
            QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        self.map_pub = self.create_publisher(ConeArray,
                                             self.get_parameter('map_topic').value, 10)
        self.pose_pub = self.create_publisher(Odometry,
                                              self.get_parameter('pose_topic').value, 20)

    # ── freeze ───────────────────────────────────────────────────────────
    def _mapping_done_cb(self, msg):
        if msg.data and not self.frozen:
            self.frozen = True
            self.get_logger().info('map frozen (%d cones); now localising only' % len(self.pts))
        elif not msg.data:
            self.frozen = False

    # ── PREDICT: integrate the raw odom's local motion onto the estimate ──
    def _odom_cb(self, msg):
        p = msg.pose.pose
        cur = np.array([p.position.x, p.position.y, _yaw(p.orientation)])
        self.last_odom_msg = msg
        if self.odom_prev is None:
            self.odom_prev = cur
            self.pose = cur.copy()
            return
        dx, dy = cur[0] - self.odom_prev[0], cur[1] - self.odom_prev[1]
        dth = _wrap(cur[2] - self.odom_prev[2])
        th0 = self.odom_prev[2]
        # motion in the body frame (drift is in the accumulated pose, not this delta)
        fwd = dx * np.cos(th0) + dy * np.sin(th0)
        lat = -dx * np.sin(th0) + dy * np.cos(th0)
        c, s = np.cos(self.pose[2]), np.sin(self.pose[2])
        self.pose[0] += fwd * c - lat * s
        self.pose[1] += fwd * s + lat * c
        self.pose[2] = _wrap(self.pose[2] + dth)
        self.odom_prev = cur
        self._publish_pose(msg)

    def _publish_pose(self, src):
        out = Odometry()
        out.header.stamp = src.header.stamp
        out.header.frame_id = self.world_frame
        out.child_frame_id = src.child_frame_id or 'base_link'
        out.pose.pose.position.x = float(self.pose[0])
        out.pose.pose.position.y = float(self.pose[1])
        out.pose.pose.orientation.z = float(np.sin(self.pose[2] / 2.0))
        out.pose.pose.orientation.w = float(np.cos(self.pose[2] / 2.0))
        out.twist = src.twist   # velocity from wheel odom is accurate
        self.pose_pub.publish(out)

    # ── CORRECT: align detections to landmarks, nudge the pose ───────────
    def _cones_cb(self, msg):
        x, y, th = self.pose
        c, s = np.cos(th), np.sin(th)
        det, cls = [], []
        for cone in msg.cones:
            if np.hypot(cone.x, cone.y) > self.map_max_range:
                continue
            det.append(np.array([x + c * cone.x - s * cone.y,
                                  y + s * cone.x + c * cone.y]))
            cls.append(cone.classification)

        self._correct_pose(det, cls)
        if not self.frozen:
            # re-project with the corrected pose before adding to the map
            x, y, th = self.pose
            c, s = np.cos(th), np.sin(th)
            for cone, cl in zip(msg.cones, cls):
                if np.hypot(cone.x, cone.y) > self.map_max_range:
                    continue
                w = np.array([x + c * cone.x - s * cone.y,
                              y + s * cone.x + c * cone.y])
                self._add(w, cl)
        self._publish_map(msg.header.stamp)
        if self.last_odom_msg is not None:
            self._publish_pose(self.last_odom_msg)

    def _correct_pose(self, det, cls):
        if len(self.pts) < self.corr_min_map or len(det) == 0:
            return
        arr = np.asarray(self.pts)
        maj = [self._majority(j) for j in range(len(arr))]
        offsets = []
        for p, cl in zip(det, cls):
            dists = np.linalg.norm(arr - p, axis=1)
            best_j, best_d = None, self.corr_gate
            for j in range(len(arr)):
                if self.hits[j] >= self.min_hits and maj[j] == cl and dists[j] < best_d:
                    best_d, best_j = dists[j], j
            if best_j is not None:
                offsets.append(arr[best_j] - p)   # how far this detection is from its landmark
        if len(offsets) < self.corr_min_matches:
            return
        # Robust position correction: with real perception (class flicker, false
        # positives) some matches are wrong, so a full rigid (rotation) fit gets
        # corrupted and the pose jumps -- the same instability the map-drag loop
        # closure had. The component-wise MEDIAN offset ignores those outliers and
        # gives a stable translational pull toward map consistency. Heading is
        # left to the (locally accurate) odometry; only accumulated position drift
        # needs correcting.
        shift = np.median(np.asarray(offsets), axis=0)
        self.pose[:2] = self.pose[:2] + self.corr_damping * shift

    # ── map maintenance (proximity association + majority-vote colour) ───
    def _majority(self, j):
        v = self.votes[j]
        return max(v, key=v.get)

    def _add(self, world, cls):
        if self.pts:
            arr = np.asarray(self.pts)
            dists = np.linalg.norm(arr - world, axis=1)
            best_j, best_d = None, self.assoc
            for j in range(len(arr)):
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
        order = np.argsort(self.hits)
        keep = sorted(order[len(self.pts) - self.max_points:].tolist())
        self.pts = [self.pts[i] for i in keep]
        self.hits = [self.hits[i] for i in keep]
        self.votes = [self.votes[i] for i in keep]

    def _publish_map(self, stamp):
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
        self.map_pub.publish(out)


def main(args=None):
    rclpy.init(args=args)
    node = SlamEkf()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()


if __name__ == '__main__':
    main()
