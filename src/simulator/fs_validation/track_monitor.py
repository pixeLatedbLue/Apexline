import json
import math

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy

from nav_msgs.msg import Odometry, Path
from geometry_msgs.msg import Pose, PoseArray, PoseStamped
from std_msgs.msg import Float32, Int32, Bool, String
from visualization_msgs.msg import Marker, MarkerArray


CONE_RGB = {
    "blue": (0.10, 0.40, 0.95),
    "yellow": (0.95, 0.80, 0.10),
    "orange": (0.95, 0.45, 0.05),
}
LOOP_TRACKS = ("trackdrive", "test_trackdrive")


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def world_to_odom(points, start_pose):
    sx, sy, syaw = start_pose
    c, s = math.cos(-syaw), math.sin(-syaw)
    out = []
    for x, y in points:
        dx, dy = float(x) - sx, float(y) - sy
        out.append((c * dx - s * dy, s * dx + c * dy))
    return out


def nearest_distance(px, py, polyline, closed=True):
    """Distance from a point to a polyline, measured to its SEGMENTS.

    Measuring to the nearest VERTEX overstates the distance by up to half the
    point spacing (measured on a generated trackdrive: mean 0.46 m vs a true
    0.25 m). For an OPEN track the end segments are extended, because the car
    legitimately runs past the end of the centerline -- the acceleration braking
    zone continues ~7 m beyond the last cone, which otherwise scored as
    "off course" on a sprint that never left the lane.
    """
    if polyline is None or len(polyline) == 0:
        return None
    if len(polyline) == 1:
        return float(math.hypot(polyline[0, 0] - px, polyline[0, 1] - py))
    a = polyline
    b = np.roll(polyline, -1, axis=0)
    if not closed:
        a, b = a[:-1], b[:-1]
    ab = b - a
    denom = np.einsum("ij,ij->i", ab, ab)
    denom[denom == 0.0] = 1e-9
    p = np.array([px, py], float)
    t = np.einsum("ij,ij->i", p - a, ab) / denom
    if closed:
        t = np.clip(t, 0.0, 1.0)
    else:
        # extend only the first and last segments, clamp the interior
        t_clipped = np.clip(t, 0.0, 1.0)
        t_clipped[0] = min(t[0], 1.0)
        t_clipped[-1] = max(t[-1], 0.0)
        t = t_clipped
    proj = a + t[:, None] * ab
    return float(np.min(np.linalg.norm(proj - p, axis=1)))


def load_artifacts(generated_dir, cones_file):
    from fs_track_generator.artifacts import (latest_generated_world,
                                              read_structured_file)
    from pathlib import Path
    if cones_file:
        cones_path = Path(cones_file)
        stem = cones_path.name.replace("_cones.yaml", "")
        base = cones_path.parent
        files = {
            "cones": cones_path,
            "meta": base / (stem + "_meta.yaml"),
            "layout": base / (stem + "_layout.yaml"),
        }
    else:
        files = latest_generated_world(generated_dir or None)

    cones_payload = read_structured_file(files["cones"])
    cones = [(c["x"], c["y"], str(c.get("color", "")).lower())
             for c in cones_payload.get("cones", [])]
    track_type = cones_payload.get("track_type", "")

    start_pose = None
    centerline = []
    if files.get("layout") is not None and files["layout"].exists():
        lay = read_structured_file(files["layout"])
        sp = lay.get("start_pose")
        if sp:
            start_pose = (float(sp["x"]), float(sp["y"]), float(sp["yaw"]))
        centerline = lay.get("centerline", [])
    if start_pose is None and files.get("meta") is not None and files["meta"].exists():
        meta = read_structured_file(files["meta"])
        sp = meta.get("start_pose")
        if sp:
            start_pose = (float(sp["x"]), float(sp["y"]), float(sp["yaw"]))
        track_type = meta.get("track_type", track_type)
    return track_type, cones, centerline, start_pose, str(files["cones"])


class TrackMonitor(Node):
    def __init__(self):
        super().__init__("track_monitor")

        self.declare_parameter("generated_dir", "")
        self.declare_parameter("cones_file", "")
        self.declare_parameter("odom_topic", "/odometry/wheels")
        self.declare_parameter("frame_id", "odom")
        self.declare_parameter("cone_hit_radius", 0.9)
        self.declare_parameter("off_course_distance", 2.5)
        self.declare_parameter("lap_min_distance", 20.0)
        self.declare_parameter("lap_close_radius", 4.0)
        # half-width of the finish line; the racing line can rejoin the
        # start/finish several metres off the start point
        self.declare_parameter("finish_line_halfwidth", 8.0)
        self.declare_parameter("acceleration_finish_m", 75.0)

        self.frame_id = self.get_parameter("frame_id").value
        self.cone_hit_radius = float(self.get_parameter("cone_hit_radius").value)
        self.off_course_distance = float(self.get_parameter("off_course_distance").value)
        self.lap_min_distance = float(self.get_parameter("lap_min_distance").value)
        self.lap_close_radius = float(self.get_parameter("lap_close_radius").value)
        self.finish_line_halfwidth = float(
            self.get_parameter("finish_line_halfwidth").value)
        self.accel_finish = float(self.get_parameter("acceleration_finish_m").value)

        track_type, cones, centerline, start_pose, source = load_artifacts(
            self.get_parameter("generated_dir").value,
            self.get_parameter("cones_file").value)
        if start_pose is None:
            self.get_logger().warn("No start_pose found; assuming odom == world.")
            start_pose = (0.0, 0.0, 0.0)

        self.track_type = track_type
        self.is_loop = track_type in LOOP_TRACKS
        self.start_pose = start_pose
        self._cones_world = cones
        self._centerline_world = centerline
        # The odom frame is NOT known until the first odometry message arrives, so
        # the transform is deferred to _resolve_frame(). Assuming it here is what
        # made this node's numbers meaningless the first time it was ever run:
        # gz's OdometryPublisher reports the model pose in WORLD coordinates, so
        # subtracting the start pose rotated the whole ground truth away from the
        # car by the start yaw (1.864 rad on a generated trackdrive) -- giving 60%
        # off-course and 0 laps on a run the planner drove cleanly.
        self._frame_resolved = False
        self.start_odom = start_pose
        self._apply_frame(identity=True)
        self.get_logger().info(
            "track=%s cones=%d centerline=%d from %s"
            % (track_type, len(self.cones_odom),
               0 if self.centerline is None else len(self.centerline), source))

        self.pose = None
        self.prev_xy = None
        self.t0 = None
        self.traveled = 0.0
        self.away = False
        self._prev_along = None
        self.lap_count = 0
        self.last_lap_t = None
        self.best_lap = None
        self.last_lap_time = None
        self.hit = set()
        self.off_course = False
        self.off_course_events = 0
        self.finished = False

        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.marker_pub = self.create_publisher(MarkerArray, "/ground_truth/cones_markers", latched)
        self.center_pub = self.create_publisher(Path, "/ground_truth/centerline", latched)
        self.cone_pubs = {
            color: self.create_publisher(PoseArray, "/ground_truth/cones/" + color, latched)
            for color in CONE_RGB}
        self.lap_time_pub = self.create_publisher(Float32, "/validation/lap_time", 10)
        self.lap_count_pub = self.create_publisher(Int32, "/validation/lap_count", 10)
        self.hit_pub = self.create_publisher(Int32, "/validation/cones_hit", 10)
        self.off_pub = self.create_publisher(Bool, "/validation/off_course", 10)
        self.summary_pub = self.create_publisher(String, "/validation/summary", 10)

        self.create_subscription(
            Odometry, self.get_parameter("odom_topic").value, self.on_odom, 50)
        self.create_timer(1.0, self.publish_ground_truth)
        self.create_timer(0.5, self.publish_summary)

    def now(self):
        return self.get_clock().now().nanoseconds * 1e-9

    def publish_ground_truth(self):
        stamp = self.get_clock().now().to_msg()
        markers = MarkerArray()
        by_color = {c: PoseArray() for c in CONE_RGB}
        for pa in by_color.values():
            pa.header.stamp = stamp
            pa.header.frame_id = self.frame_id
        for i, (x, y, color) in enumerate(self.cones_odom):
            pose = Pose()
            pose.position.x, pose.position.y = float(x), float(y)
            pose.orientation.w = 1.0
            if color in by_color:
                by_color[color].poses.append(pose)
            m = Marker()
            m.header.frame_id = self.frame_id
            m.header.stamp = stamp
            m.ns = "cones"
            m.id = i
            m.type = Marker.CYLINDER
            m.action = Marker.ADD
            m.pose = pose
            m.scale.x = m.scale.y = 0.25
            m.scale.z = 0.4
            r, g, b = CONE_RGB.get(color, (0.6, 0.6, 0.6))
            m.color.r, m.color.g, m.color.b, m.color.a = r, g, b, 1.0
            markers.markers.append(m)
        self.marker_pub.publish(markers)
        for color, pa in by_color.items():
            self.cone_pubs[color].publish(pa)
        if self.centerline is not None:
            path = Path()
            path.header.stamp = stamp
            path.header.frame_id = self.frame_id
            for x, y in self.centerline:
                ps = PoseStamped()
                ps.header = path.header
                ps.pose.position.x, ps.pose.position.y = float(x), float(y)
                ps.pose.orientation.w = 1.0
                path.poses.append(ps)
            self.center_pub.publish(path)

    def _apply_frame(self, identity):
        """Project the ground truth into the frame odometry actually reports in."""
        cones = self._cones_world
        centerline = self._centerline_world
        if identity:
            pts = [(c[0], c[1]) for c in cones]
            cl = list(centerline) if centerline else []
        else:
            pts = world_to_odom([(c[0], c[1]) for c in cones], self.start_pose)
            cl = world_to_odom(centerline, self.start_pose) if centerline else []
        self.cones_odom = [(x, y, cones[i][2]) for i, (x, y) in enumerate(pts)]
        self.cone_xy = (np.array([[c[0], c[1]] for c in self.cones_odom], float)
                        if self.cones_odom else np.zeros((0, 2)))
        self.centerline = np.array(cl, float) if cl else None

    def _resolve_frame(self, px, py, pyaw):
        """Decide once, from the first pose, whether odom == world.

        Two conventions exist in the wild: odom reporting the model pose in world
        coordinates (gz OdometryPublisher), or odom starting at the origin with
        zero yaw (a wheel-odometry integrator). Compare the first sample against
        the known start pose instead of assuming either.
        """
        self._frame_resolved = True
        sx, sy, syaw = self.start_pose
        d_world = math.hypot(px - sx, py - sy)
        d_yaw = abs(math.atan2(math.sin(pyaw - syaw), math.cos(pyaw - syaw)))
        # near the start pose AND aligned with the start heading -> odom is world
        is_world = d_world < 2.0 and d_yaw < 0.35
        self._apply_frame(identity=is_world)
        # start-relative odom puts the start at the origin, facing +x
        self.start_odom = self.start_pose if is_world else (0.0, 0.0, 0.0)
        self.get_logger().info(
            "odom frame: %s (first pose %.2f, %.2f, yaw %.3f vs start %.2f, %.2f, "
            "yaw %.3f) -- ground truth %s"
            % ("WORLD" if is_world else "START-RELATIVE", px, py, pyaw, sx, sy, syaw,
               "used as-is" if is_world else "transformed into odom"))

    def on_odom(self, msg):
        p = msg.pose.pose.position
        xy = np.array([p.x, p.y])
        t = self.now()
        if not self._frame_resolved:
            self._resolve_frame(p.x, p.y, yaw_from_quat(msg.pose.pose.orientation))
        if self.t0 is None:
            self.t0 = t
            self.last_lap_t = t
            self.prev_xy = xy
            self.pose = (p.x, p.y)
            return
        self.traveled += float(np.linalg.norm(xy - self.prev_xy))
        self.prev_xy = xy
        self.pose = (p.x, p.y)

        self.update_cone_hits(p.x, p.y)
        self.update_off_course(p.x, p.y)
        if self.is_loop:
            self.update_laps(p.x, p.y, t)
        elif self.track_type == "acceleration" and not self.finished:
            if self.traveled >= self.accel_finish:
                self.finished = True
                self.last_lap_time = t - self.t0
                self.lap_count = 1
                self.lap_time_pub.publish(Float32(data=float(self.last_lap_time)))
                self.lap_count_pub.publish(Int32(data=1))

    def update_laps(self, px, py, t):
        """Count a lap when the car CROSSES the finish line, not when it passes
        close to the start point.

        The proximity test this replaces missed every lap: the racing line rejoins
        the start/finish about 4.7 m from the start point, just outside the 4.0 m
        lap_close_radius, so a clean 2-lap run scored 0 laps. Widening the radius
        only moves the problem -- the correct test is a signed crossing of the line
        through the start pose, perpendicular to the start heading.
        """
        sx, sy, syaw = self.start_odom
        fwd = (math.cos(syaw), math.sin(syaw))
        dx, dy = px - sx, py - sy
        along = dx * fwd[0] + dy * fwd[1]          # + is past the line
        lateral = abs(-dx * fwd[1] + dy * fwd[0])  # offset across the line
        prev_along = self._prev_along
        self._prev_along = along

        d_start = math.hypot(dx, dy)
        if d_start > 2.0 * self.lap_close_radius:
            self.away = True
        crossed = (prev_along is not None and prev_along < 0.0 <= along
                   and lateral <= self.finish_line_halfwidth)
        if (self.away and crossed
                and self.traveled > self.lap_min_distance):
            if t < self.last_lap_t:
                # sim clock rewound (a restart landed on top of this node) --
                # resync instead of emitting a negative lap time
                self.last_lap_t = t
                self.traveled = 0.0
                self.away = False
                return
            self.lap_count += 1
            self.last_lap_time = t - self.last_lap_t
            self.last_lap_t = t
            if self.best_lap is None or self.last_lap_time < self.best_lap:
                self.best_lap = self.last_lap_time
            self.traveled = 0.0
            self.away = False
            self.lap_time_pub.publish(Float32(data=float(self.last_lap_time)))
            self.lap_count_pub.publish(Int32(data=self.lap_count))
            self.get_logger().info(
                "lap %d: %.2fs (best %.2fs)" % (self.lap_count, self.last_lap_time,
                                                self.best_lap))

    def update_cone_hits(self, px, py):
        if len(self.cone_xy) == 0:
            return
        d = np.hypot(self.cone_xy[:, 0] - px, self.cone_xy[:, 1] - py)
        new = 0
        for idx in np.where(d < self.cone_hit_radius)[0]:
            if int(idx) not in self.hit:
                self.hit.add(int(idx))
                new += 1
        if new:
            self.hit_pub.publish(Int32(data=len(self.hit)))
            self.get_logger().warn("cone hit; total DOO=%d" % len(self.hit))

    def update_off_course(self, px, py):
        if self.centerline is None:
            return
        d = nearest_distance(px, py, self.centerline, closed=self.is_loop)
        off = d is not None and d > self.off_course_distance
        if off and not self.off_course:
            self.off_course_events += 1
            self.get_logger().warn("off course (%.1f m from centerline)" % d)
        if off != self.off_course:
            self.off_course = off
            self.off_pub.publish(Bool(data=off))

    def publish_summary(self):
        total = (self.now() - self.t0) if self.t0 is not None else 0.0
        summary = {
            "track_type": self.track_type,
            "lap_count": self.lap_count,
            "last_lap_time": round(self.last_lap_time, 3) if self.last_lap_time else None,
            "best_lap_time": round(self.best_lap, 3) if self.best_lap else None,
            "total_time": round(total, 3),
            "cones_hit": len(self.hit),
            "off_course_now": self.off_course,
            "off_course_events": self.off_course_events,
            "distance_m": round(self.traveled, 2),
            "finished": self.finished,
        }
        self.summary_pub.publish(String(data=json.dumps(summary)))


def main(args=None):
    rclpy.init(args=args)
    node = TrackMonitor()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
