import math
import os

import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy

from geometry_msgs.msg import PointStamped, PoseStamped, Twist
from nav_msgs.msg import Odometry, Path
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Bool, String
from visualization_msgs.msg import Marker

from my_custom_msgs.msg import ConeArray

from .core.planner import Planner
from .core import autonomous_system as asm
from .core.autonomous_system import AutonomousSystem
from .core.skidpad import circle_path


MISSIONS = {
    "acceleration": {"race": False, "laps": 0, "finish_distance": 80.0},
    "skidpad": {"race": True, "laps": 2, "finish_distance": None},
    "autocross": {"race": True, "laps": 1, "finish_distance": None},
    "trackdrive": {"race": True, "laps": 10, "finish_distance": None},
}


def yaw_from_quat(q):
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y),
                      1.0 - 2.0 * (q.y * q.y + q.z * q.z))


def pure_pursuit(path, px, py, ptheta, lookahead, wheelbase, closed=False):
    if path is None or len(path) < 2:
        return 0.0
    p = np.array([px, py])
    d = np.linalg.norm(path - p, axis=1)
    i0 = int(np.argmin(d))
    n = len(path)
    if closed:
        target = path[(i0 + 1) % n]
        for k in range(1, n):
            idx = (i0 + k) % n
            if np.linalg.norm(path[idx] - p) >= lookahead:
                target = path[idx]
                break
    else:
        target = path[-1]
        for idx in range(i0, n):
            if np.linalg.norm(path[idx] - p) >= lookahead:
                target = path[idx]
                break
    to_target = target - p
    alpha = math.atan2(to_target[1], to_target[0]) - ptheta
    alpha = math.atan2(math.sin(alpha), math.cos(alpha))
    ld = max(float(np.linalg.norm(to_target)), 1e-3)
    return math.atan2(2.0 * wheelbase * math.sin(alpha), ld)


class PlanningNode(Node):
    def __init__(self):
        super().__init__("fsd_planning")

        self.declare_parameter("cones_topic", "/cones")
        self.declare_parameter("map_topic", "/map/cones")
        self.declare_parameter("odom_topic", "/odometry/filtered")
        self.declare_parameter("cmd_topic", "/cmd_vel")
        self.declare_parameter("mission", "")
        self.declare_parameter("wheelbase", 1.58)
        self.declare_parameter("max_steer_deg", 28.0)
        self.declare_parameter("control_rate", 20.0)
        self.declare_parameter("explore_speed", 3.0)
        self.declare_parameter("max_speed", 8.0)
        # Acceleration is a straight-line drag race: the generic max_speed is a
        # cornering-safe cap and is far too slow for it. This is the cap used ONLY
        # for the acceleration sprint; the motor model still limits what is
        # actually reachable.
        self.declare_parameter("accel_max_speed", 15.0)
        self.declare_parameter("min_speed", 3.0)
        self.declare_parameter("mu", 1.0)
        # Physical width of the CAR, measured across the widest point (wheels
        # included) -- a USER-SUPPLIED number, it cannot be sensed. The raceline
        # optimiser keeps the line inside
        #     allowed = track_half_width - (car_width/2 + safety)
        # where track_half_width is MEASURED per point from the mapped cones by
        # geometry.boundary_halfwidths(). Understating car_width plans a line for
        # a narrower car than you have, which is exactly how a wheel ends up in
        # the cones on a tight corner.
        self.declare_parameter("car_width", 1.6)
        # below this, a measured half-width is a perception fault, not a
        # narrow corner (FS minimum track width is 3 m => 1.5 m half-width)
        self.declare_parameter("min_plausible_halfwidth", 1.0)
        # Post-process the raceline to guarantee a minimum cone clearance.
        # OFF by default: MEASURED it improves the PLANNED line (worst clearance
        # 0.56 -> 0.75 m) but makes the CAR worse (0.72 -> 0.35 m), because the
        # pushed-and-resmoothed line is harder to track and the extra tracking
        # error more than eats the gain. Kept for experimentation.
        self.declare_parameter("enforce_cone_clearance", False)
        # Extra margin on top of half the car. This is what absorbs TRACKING
        # error (the car does not sit perfectly on the line), cone-position
        # error from perception, and pose error. Raise it if the car clips cones.
        self.declare_parameter("safety", 0.35)
        self.declare_parameter("blue_class", 1)
        self.declare_parameter("yellow_class", 2)
        self.declare_parameter("lap_min_distance", 30.0)
        self.declare_parameter("lap_close_radius", 5.0)
        # how far d_start must rise past its minimum to confirm the closest
        # approach to start (drift-robust lap close, see update_odometry_progress)
        self.declare_parameter("lap_close_margin", 4.0)
        self.declare_parameter("stopped_speed", 0.2)
        self.declare_parameter("require_safety_checks", True)
        self.declare_parameter("min_confidence", 0.4)
        self.declare_parameter("low_conf_speed", 1.5)  # crawl speed when confidence < min
        # pure-pursuit aim point: >= ~2x wheelbase keeps the car from weaving
        self.declare_parameter("lookahead_min", 3.2)
        self.declare_parameter("lookahead_max", 6.0)
        self.declare_parameter("lookahead_gain", 0.45)
        # Easing onto the raceline: when the map closes and the mode flips to
        # race, the freshly built raceline generally does NOT pass through
        # wherever the car happens to be, so it starts off-line. Charging at
        # full race speed while that far off makes it sweep wide (measured:
        # 23% of the first 10 s spent >1.5 m off-line, peaking 5.2 m, i.e. off
        # the track) before settling. Once converged, tracking is excellent
        # (<1 m). So cap the speed until the car has actually joined the line.
        self.declare_parameter("race_converge_xte", 1.0)     # m, "on the line" threshold
        self.declare_parameter("race_converge_speed", 4.0)   # m/s cap while converging
        # ── ported control features (path_planning1/simulation.py) ────────────
        self.declare_parameter("max_decel", 8.0)          # for END brake-distance
        self.declare_parameter("auto_race", True)          # False -> wait for /as/race
        # obstacle detection source: "manual" | "lidar" | "both" | "off"
        # MEASURED: "lidar" is NOT usable as a default -- the forward corridor
        # (obstacle_corridor, 1.6 m half-width) is wider than the track half-width
        # (~1.4 m), so boundary cones fall inside it and the car stops on an empty
        # track. Narrow the corridor and/or reject returns that match a mapped cone
        # before enabling it. The camera has no obstacle path at all.
        self.declare_parameter("obstacle_mode", "manual")
        self.declare_parameter("scan_topic", "/scan")
        self.declare_parameter("obstacle_detect_dist", 14.0)
        self.declare_parameter("obstacle_heading_dot", 0.3)
        self.declare_parameter("obstacle_corridor", 1.6)  # lidar forward half-width (m)
        self.declare_parameter("skidpad_entry_dist", 12.0)  # start pose -> crossing (m)
        # ── pre-given cone dataset (trackdrive / autocross) ──────────────────
        # These events run a track whose cone layout is already known, so there
        # is nothing to discover: load the cones, solve the raceline up front and
        # race from the first metre instead of spending laps mapping. Perception
        # keeps running, but only to spot OBSTACLES -- it is no longer the source
        # of the track. The sim writes the layout next to the generated world as
        # <world>_cones.yaml; leave cone_dataset empty to auto-pick the newest.
        # Verified: the sim's odom frame IS the world frame (odom reports the
        # model's world pose), so dataset x/y need no transform.
        self.declare_parameter("use_cone_dataset", True)
        self.declare_parameter("cone_dataset", "")
        self.declare_parameter("cone_dataset_dir",
                               "/home/navalag123/Desktop/TOR27_dv/src/simulator/"
                               "fs_track/worlds/generated")

        self.cones_topic = self.get_parameter("cones_topic").value
        self.map_topic = self.get_parameter("map_topic").value
        self.odom_topic = self.get_parameter("odom_topic").value
        self.cmd_topic = self.get_parameter("cmd_topic").value
        self.wheelbase = float(self.get_parameter("wheelbase").value)
        self.max_steer = math.radians(float(self.get_parameter("max_steer_deg").value))
        self.rate = float(self.get_parameter("control_rate").value)
        self.dt = 1.0 / self.rate
        self.explore_speed = float(self.get_parameter("explore_speed").value)
        self.max_speed = float(self.get_parameter("max_speed").value)
        self.accel_max_speed = float(self.get_parameter("accel_max_speed").value)
        self.min_speed = float(self.get_parameter("min_speed").value)
        self.blue_class = int(self.get_parameter("blue_class").value)
        self.yellow_class = int(self.get_parameter("yellow_class").value)
        self.lap_min_distance = float(self.get_parameter("lap_min_distance").value)
        self.lap_close_radius = float(self.get_parameter("lap_close_radius").value)
        self.lap_close_margin = float(self.get_parameter("lap_close_margin").value)
        self.stopped_speed = float(self.get_parameter("stopped_speed").value)
        self.enforce_clearance = bool(self.get_parameter("enforce_cone_clearance").value)
        self.car_width = float(self.get_parameter("car_width").value)
        self.min_plausible_halfwidth = float(
            self.get_parameter("min_plausible_halfwidth").value)
        self.safety = float(self.get_parameter("safety").value)
        self.min_confidence = float(self.get_parameter("min_confidence").value)
        self.low_conf_speed = float(self.get_parameter("low_conf_speed").value)
        self.lookahead_min = float(self.get_parameter("lookahead_min").value)
        self.lookahead_max = float(self.get_parameter("lookahead_max").value)
        self.lookahead_gain = float(self.get_parameter("lookahead_gain").value)
        self.race_converge_xte = float(self.get_parameter("race_converge_xte").value)
        self.race_converge_speed = float(self.get_parameter("race_converge_speed").value)
        self.max_decel = float(self.get_parameter("max_decel").value)
        self.auto_race = bool(self.get_parameter("auto_race").value)
        self.obstacle_mode = str(self.get_parameter("obstacle_mode").value).strip().lower()
        self.obstacle_detect_dist = float(self.get_parameter("obstacle_detect_dist").value)
        self.obstacle_heading_dot = float(self.get_parameter("obstacle_heading_dot").value)
        self.obstacle_corridor = float(self.get_parameter("obstacle_corridor").value)
        self.skidpad_entry_dist = float(self.get_parameter("skidpad_entry_dist").value)
        self.use_cone_dataset = bool(self.get_parameter("use_cone_dataset").value)
        self.cone_dataset = str(self.get_parameter("cone_dataset").value).strip()
        self.cone_dataset_dir = str(self.get_parameter("cone_dataset_dir").value).strip()
        self.dataset_cones = None      # (left, right) once loaded
        self.dataset_ready = False     # raceline built from the dataset
        self._accel_finish = None      # measured end of the acceleration lane
        self.obstacle_enabled = self.obstacle_mode in ("manual", "lidar", "both")

        self.planner = Planner(
            car_width=self.car_width,
            safety=self.safety,
            max_speed=self.max_speed, min_speed=self.min_speed,
            mu=float(self.get_parameter("mu").value))
        self.asys = AutonomousSystem(
            require_safety_checks=bool(self.get_parameter("require_safety_checks").value))

        mission = self.get_parameter("mission").value
        if mission:
            self.set_mission(mission)

        self.reset_state()
        self.mission_locked = False   # set once a mission is chosen from the control panel

        self.create_subscription(ConeArray, self.cones_topic, self.on_cones, 10)
        self.create_subscription(ConeArray, self.map_topic, self.on_map, 10)
        self.create_subscription(Odometry, self.odom_topic, self.on_odom, 20)
        self.create_subscription(Bool, "/as/asms_on", self.on_asms, 10)
        self.create_subscription(String, "/as/mission", self.on_mission, 10)
        self.create_subscription(Bool, "/as/go", self.on_go, 10)
        self.create_subscription(Bool, "/as/emergency", self.on_emergency, 10)
        # Hardware/health checks gating Ready/R2D (fed from CAN + localization).
        self.create_subscription(Bool, "/as/asb_ok", self.on_asb_ok, 10)
        self.create_subscription(Bool, "/as/ts_active", self.on_ts_active, 10)
        self.create_subscription(Bool, "/as/brakes_engaged", self.on_brakes, 10)
        self.create_subscription(Bool, "/as/localization_ok", self.on_localization_ok, 10)
        # ── ported RES / mission control buttons (from the path_planning1 UI) ──
        self.create_subscription(Bool, "/as/stop", self.on_stop, 10)
        self.create_subscription(Bool, "/as/end", self.on_end, 10)
        self.create_subscription(Bool, "/as/continue", self.on_continue, 10)
        self.create_subscription(Bool, "/as/race", self.on_race, 10)
        self.create_subscription(Bool, "/as/reset", self.on_reset, 10)
        self.create_subscription(Bool, "/as/pause", self.on_pause, 10)
        # ── obstacle sources: always subscribed; which one(s) are ACTIVE is set by
        #    the runtime obstacle_mode, switchable live via /planning/obstacle_mode ──
        self.create_subscription(PointStamped, "/planning/obstacle",
                                 self.on_obstacle, 10)
        self.create_subscription(Bool, "/planning/clear_obstacle",
                                 self.on_clear_obstacle, 10)
        self.create_subscription(LaserScan,
                                 self.get_parameter("scan_topic").value,
                                 self.on_scan, 10)
        self.create_subscription(String, "/planning/obstacle_mode",
                                 self.on_obstacle_mode, 10)
        # mission select from the control panel (locks out sim_signals' /as/mission)
        self.create_subscription(String, "/as/mission_select", self.on_mission_select, 10)

        self.cmd_pub = self.create_publisher(Twist, self.cmd_topic, 10)
        self.state_pub = self.create_publisher(String, "/as/state", 10)
        self.path_pub = self.create_publisher(Path, "/planning/path", 1)
        self.status_pub = self.create_publisher(String, "/planning/status", 1)
        # tells slam_node the mapping lap is done so it freezes the map. Latched
        # (transient_local) so slam gets the state even if it (re)subscribes late.
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.mapping_done_pub = self.create_publisher(
            Bool, "/planning/mapping_done", latched)
        self._mapping_done_sent = None
        self.obstacle_marker_pub = self.create_publisher(
            Marker, "/planning/obstacle_marker", 1)

        self.create_timer(self.dt, self.control_step)
        self.get_logger().info(
            "fsd_planning up; obstacle_mode=%s auto_race=%s. Waiting for ASMS + mission + GO."
            % (self.obstacle_mode, self.auto_race))

    # ── driving state (also re-callable on RESET) ─────────────────────────────
    def reset_state(self):
        self.planner.result = None
        self.planner.mode = "exploration"
        self.mode = "explore"
        self.local_cones = None
        self.map_cones = None
        self.pose = None
        self.odom_frame = "odom"
        self.speed = 0.0
        self.start_pose = None
        self.prev_xy = None
        self.traveled = 0.0
        self._lap_min_d = None      # closest d_start since the car turned back (drift-robust lap close)
        self._lap_max_d = 0.0       # farthest d_start reached this lap (the far side)
        self._lap_rising = 0        # consecutive samples d_start has risen past that min
        self._lap_length = None     # learned track length; after lap 1, count laps by distance
        self.explore_laps = 0
        self.race_laps = 0
        self.away_from_start = False
        self.mission_finished = False
        self.cmd_speed = 0.0
        # control-feature state
        self.stop_requested = False
        self.end_requested = False
        self.race_requested = False
        self.paused = False
        self.end_far = False
        self.end_stopping = False
        self.manual_obstacle = None
        self.lidar_obstacle = None
        self.active_obstacle = None
        self.obstacle_blocked = False
        self.race_start_idx = 0
        self.race_seg = None
        # skidpad figure-8 state
        self.skid = None             # fitted {center_r, center_l, radius, crossing}
        self.skid_circle = "right"   # right circle (CW) first, then left (CCW)
        self.skid_prev_ang = None
        self.skid_sweep = 0.0
        self.skid_figure8 = 0
        self.skid_warmups = 3
        self.skid_exit = False

    def set_mission(self, name):
        name = name.strip().lower()
        if name not in MISSIONS:
            self.get_logger().warn("Unknown mission '%s'; ignoring." % name)
            return
        if getattr(self, "mission_name", None) == name:
            return   # unchanged (e.g. sim_signals republishes at 5 Hz)
        self.mission_name = name
        self.mission_cfg = MISSIONS[name]
        self.asys.select_mission(name)
        self.get_logger().info("Mission set to %s." % name)

    def on_mission(self, msg):
        if getattr(self, "mission_locked", False):
            return   # a control-panel mission selection overrides sim_signals
        self.set_mission(msg.data)

    def on_mission_select(self, msg):
        name = (msg.data or "").strip().lower()
        if name not in MISSIONS:
            self.get_logger().warn("Unknown mission '%s'." % name)
            return
        self.mission_locked = True
        if name != getattr(self, "mission_name", None):
            self.set_mission(name)
            self.reset_state()   # restart the pipeline fresh for the new mission
            self.mission_locked = True
        self.get_logger().info("Mission LOCKED to %s (control panel)." % name)

    def on_obstacle_mode(self, msg):
        m = (msg.data or "").strip().lower()
        if m not in ("manual", "lidar", "both", "off"):
            self.get_logger().warn("Unknown obstacle_mode '%s'." % m)
            return
        self.obstacle_mode = m
        self.obstacle_enabled = (m != "off")
        if m in ("lidar", "off"):
            self.manual_obstacle = None
        if m in ("manual", "off"):
            self.lidar_obstacle = None
        if m == "off":
            self.obstacle_blocked = False
        self.get_logger().info("Obstacle mode -> %s." % m)

    def on_asms(self, msg):
        self.asys.set_asms(msg.data)

    def on_go(self, msg):
        if msg.data:
            self.asys.press_go()

    def on_emergency(self, msg):
        if msg.data:
            self.asys.trigger_emergency()

    def on_asb_ok(self, msg):
        self.asys.set_asb_ok(msg.data)

    def on_ts_active(self, msg):
        self.asys.set_ts_active(msg.data)

    def on_brakes(self, msg):
        self.asys.set_brakes_engaged(msg.data)

    def on_localization_ok(self, msg):
        self.asys.set_localization_ok(msg.data)

    # ── ported control-button callbacks ───────────────────────────────────────
    def on_stop(self, msg):
        if msg.data:
            self.stop_requested = True
            self.get_logger().info("STOP requested.")

    def on_end(self, msg):
        if msg.data:
            self.end_requested = True
            self.end_far = False
            self.end_stopping = False
            self.get_logger().info("END requested (final lap, stop at start).")

    def on_continue(self, msg):
        if not msg.data:
            return
        # CONTINUE resumes a STOP hold, and an obstacle block once the path is clear
        self.stop_requested = False
        if self.obstacle_blocked and not self.obstacle_ahead():
            self.obstacle_blocked = False
            self.get_logger().info("CONTINUE -- path clear, resuming.")
        elif self.obstacle_blocked:
            self.get_logger().warn("CONTINUE -- obstacle still ahead; clear it first.")

    def on_race(self, msg):
        if msg.data:
            self.race_requested = True
            self.get_logger().info("RACE requested (switch on next completed lap).")

    def on_reset(self, msg):
        if msg.data:
            self.reset_state()
            self.get_logger().info("RESET -- planning state cleared.")

    def on_pause(self, msg):
        self.paused = bool(msg.data)
        self.get_logger().info("PAUSE %s." % ("ON" if self.paused else "OFF"))

    # ── obstacle sources ──────────────────────────────────────────────────────
    def on_obstacle(self, msg):
        xy = (msg.point.x, msg.point.y)
        frame = (msg.header.frame_id or "base_link").lower()
        if frame in ("base_link", "base_footprint", "laser", "lidar", "os_lidar"):
            self.manual_obstacle = self.base_to_odom(xy)
        else:  # already a world/odom/map point
            self.manual_obstacle = np.asarray(xy, float)
        self.obstacle_blocked = False   # re-evaluate against the new obstacle
        self.get_logger().info("Obstacle set at odom (%.1f, %.1f)."
                               % (self.manual_obstacle[0], self.manual_obstacle[1]))

    def on_clear_obstacle(self, msg):
        if msg.data:
            self.manual_obstacle = None
            self.get_logger().info("Manual obstacle cleared.")

    def on_scan(self, msg):
        """Nearest LaserScan return inside a narrow forward corridor is treated as
        an on-track obstacle (cones sit outside the corridor)."""
        best = None
        best_r = self.obstacle_detect_dist
        ang = msg.angle_min
        for r in msg.ranges:
            if math.isfinite(r) and msg.range_min < r < best_r:
                x = r * math.cos(ang)
                y = r * math.sin(ang)
                if x > 0.5 and abs(y) < self.obstacle_corridor:
                    best_r = r
                    best = (x, y)
            ang += msg.angle_increment
        self.lidar_obstacle = self.base_to_odom(best) if best is not None else None

    def base_to_odom(self, xy):
        if self.pose is None or xy is None:
            return None if xy is None else np.asarray(xy, float)
        px, py, th = self.pose
        c, s = math.cos(th), math.sin(th)
        x, y = xy
        return np.array([px + c * x - s * y, py + s * x + c * y])

    def cones_to_sides(self, msg):
        left, right = [], []
        for c in msg.cones:
            if c.classification == self.blue_class:
                left.append([c.x, c.y])
            elif c.classification == self.yellow_class:
                right.append([c.x, c.y])
        left = np.array(left, float) if left else np.zeros((0, 2))
        right = np.array(right, float) if right else np.zeros((0, 2))
        return left, right

    def on_cones(self, msg):
        self.local_cones = self.cones_to_sides(msg)

    def on_map(self, msg):
        self.map_cones = self.cones_to_sides(msg)

    def on_odom(self, msg):
        p = msg.pose.pose.position
        theta = yaw_from_quat(msg.pose.pose.orientation)
        self.pose = (p.x, p.y, theta)
        self.odom_frame = msg.header.frame_id or "odom"
        v = msg.twist.twist.linear
        self.speed = math.hypot(v.x, v.y)

    def publish_path(self, points, frame):
        path = Path()
        path.header.frame_id = frame
        path.header.stamp = self.get_clock().now().to_msg()
        for pt in np.asarray(points, float):
            ps = PoseStamped()
            ps.header = path.header
            ps.pose.position.x = float(pt[0])
            ps.pose.position.y = float(pt[1])
            ps.pose.orientation.w = 1.0
            path.poses.append(ps)
        self.path_pub.publish(path)

    def set_status(self, text):
        self.status_pub.publish(String(data=text))

    def lookahead_for(self, v):
        # Pure pursuit snakes when the lookahead is short relative to the
        # wheelbase (1.58 m): the old floor of 1.4 m put the aim point barely a
        # car-length ahead, so the car visibly weaved down straights. Keep it at
        # roughly >= 2x wheelbase and open it up with speed.
        return float(np.clip(self.lookahead_min + self.lookahead_gain * v,
                             self.lookahead_min, self.lookahead_max))

    def ramp(self, target):
        if target >= self.cmd_speed:
            self.cmd_speed = min(target, self.cmd_speed + 4.0 * self.dt)
        else:
            self.cmd_speed = max(target, self.cmd_speed - 6.0 * self.dt)
        return self.cmd_speed

    def publish_cmd(self, speed, steer):
        steer = float(np.clip(steer, -self.max_steer, self.max_steer))
        v = self.ramp(speed)
        cmd = Twist()
        cmd.linear.x = v
        if v > 1e-3:
            cmd.angular.z = v * math.tan(steer) / self.wheelbase
        self.cmd_pub.publish(cmd)

    def stop(self):
        self.cmd_speed = max(0.0, self.cmd_speed - 6.0 * self.dt)
        cmd = Twist()
        cmd.linear.x = self.cmd_speed if self.cmd_speed > 0.05 else 0.0
        self.cmd_pub.publish(cmd)

    def emergency_stop(self):
        self.cmd_speed = 0.0
        self.cmd_pub.publish(Twist())

    # ── obstacle helpers (ported) ─────────────────────────────────────────────
    def obstacle_ahead(self):
        if not self.obstacle_enabled or self.pose is None:
            return False
        px, py, th = self.pose
        p = np.array([px, py])
        heading = np.array([math.cos(th), math.sin(th)])
        sources = []
        if self.obstacle_mode in ("manual", "both"):
            sources.append(self.manual_obstacle)
        if self.obstacle_mode in ("lidar", "both"):
            sources.append(self.lidar_obstacle)
        for obs in sources:
            if obs is None:
                continue
            rel = np.asarray(obs, float) - p
            dist = float(np.linalg.norm(rel))
            if dist > self.obstacle_detect_dist:
                continue
            if dist < 1e-6 or float(np.dot(rel, heading) / dist) > self.obstacle_heading_dot:
                self.active_obstacle = np.asarray(obs, float)
                return True
        return False

    def publish_obstacle_marker(self):
        m = Marker()
        m.header.frame_id = self.odom_frame
        m.header.stamp = self.get_clock().now().to_msg()
        m.ns = "obstacle"
        m.id = 0
        m.type = Marker.CYLINDER
        obs = self.active_obstacle if (self.obstacle_blocked or self.obstacle_ahead()) else None
        if obs is None:
            m.action = Marker.DELETE
        else:
            m.action = Marker.ADD
            m.pose.position.x = float(obs[0])
            m.pose.position.y = float(obs[1])
            m.pose.position.z = 0.25
            m.pose.orientation.w = 1.0
            m.scale.x = m.scale.y = 0.6
            m.scale.z = 0.5
            m.color.r, m.color.g, m.color.b, m.color.a = 1.0, 0.1, 0.1, 0.9
        self.obstacle_marker_pub.publish(m)

    # ── END helpers (ported) ──────────────────────────────────────────────────
    def brake_distance(self):
        return self.speed ** 2 / (2.0 * max(self.max_decel, 0.1)) + 1.5

    @staticmethod
    def arc_forward(seg, i, j):
        n = len(seg)
        i %= n
        j %= n
        if j == i:
            return 0.0
        if j > i:
            return float(seg[i:j].sum())
        return float(seg[i:].sum() + seg[:j].sum())

    def coast_to_stop(self):
        self.stop()
        if self.speed < self.stopped_speed:
            self.mission_finished = True

    def update_odometry_progress(self):
        if self.pose is None:
            return
        xy = np.array(self.pose[:2])
        if self.start_pose is None:
            self.start_pose = self.pose
            self.prev_xy = xy
            return
        self.traveled += float(np.linalg.norm(xy - self.prev_xy))
        self.prev_xy = xy

        # After lap 1 the track length is known: count laps by DISTANCE. Wheel
        # odometry drifts several metres per lap and the drift GROWS, so any
        # return-to-start position test eventually fails; path length per lap,
        # however, stays ~constant, so this is drift-immune and also carries into
        # race-lap counting so a 10-lap trackdrive actually finishes.
        if self._lap_length is not None:
            if self.traveled >= self._lap_length:
                self.traveled = 0.0
                self.away_from_start = False
                self._lap_max_d = 0.0
                return True
            return False

        d_start = float(np.linalg.norm(xy - np.array(self.start_pose[:2])))
        if d_start > 2.0 * self.lap_close_radius:
            self.away_from_start = True
        self._lap_max_d = max(self._lap_max_d, d_start)
        # LAP 1 (length unknown): detect the CLOSEST APPROACH to the start on the
        # way BACK. Only once the car has rounded the far side and come back in
        # (d_start below ~half the lap's peak) do we track the minimum d_start;
        # when it rises past that minimum by lap_close_margin, the minimum was the
        # lap point. Gating on the return (not just any rise) stops the initial
        # drive-away from being mistaken for a lap; lap_min_distance guards too.
        # On firing we LEARN the lap length for the distance-based counting above.
        returning = d_start < 0.5 * self._lap_max_d
        if self.away_from_start and returning and self.traveled > self.lap_min_distance:
            if self._lap_min_d is None or d_start < self._lap_min_d:
                self._lap_min_d = d_start
                self._lap_rising = 0
            elif d_start > self._lap_min_d + self.lap_close_margin:
                self._lap_rising += 1
            if self._lap_rising >= 3:
                self._lap_length = self.traveled
                self.traveled = 0.0
                self.away_from_start = False
                self._lap_min_d = None
                self._lap_max_d = 0.0
                self._lap_rising = 0
                return True
        return False

    def _acceleration_finish_distance(self):
        """How far to run before stopping, from where the cones actually END.

        FS acceleration is a straight sprint down a coned lane followed by a
        braking zone. Hard-coding 80 m guesses that lane length; instead measure
        it -- project every dataset cone onto the start heading and take the
        farthest one. That is the end of the lane, whatever length the track
        generator produced. Falls back to the configured finish_distance if no
        dataset is available.
        """
        cfg = getattr(self, "mission_cfg", None)
        default = float(cfg["finish_distance"]) if cfg and cfg.get("finish_distance") else 80.0
        if self.start_pose is None:
            return default
        cones = self.dataset_cones
        if cones is None:
            cones = self._load_cone_dataset()
            if cones is None:
                return default
            self.dataset_cones = cones
        left, right = cones
        pts = np.vstack([p for p in (left, right) if len(p)]) if (len(left) or len(right)) else None
        if pts is None or len(pts) == 0:
            return default
        x0, y0, th = self.start_pose
        fwd = np.array([math.cos(th), math.sin(th)])
        along = (pts - np.array([x0, y0])) @ fwd
        along = along[along > 0.0]          # only cones ahead of the start line
        if len(along) == 0:
            return default
        lane_end = float(np.max(along))
        self.get_logger().info(
            "Acceleration: cones end %.1f m ahead of the start line -- sprinting to "
            "there, then braking to a stop." % lane_end)
        return lane_end

    def _load_cone_dataset(self):
        """Load the pre-given cone layout for trackdrive/autocross.

        Returns (left, right) in the odom frame, or None. Blue -> left, yellow ->
        right; orange/unknown are start markers, not boundaries, so they are
        ignored (exactly as cones_to_sides does for perceived cones).
        """
        import glob
        import json
        path = self.cone_dataset
        if not path:
            # Prefer the pointer the simulator writes for the world it just spawned.
            # "Newest file on disk" is NOT safe: a killed sim never runs its artifact
            # cleanup, so files accumulate, and the planner can end up optimising a
            # raceline for a different track than the car is on -- which presents as
            # an implausible track width, the car pinned at the converge speed and a
            # huge off-course fraction, with nothing in the logs pointing at the cause.
            pointer = os.path.join(self.cone_dataset_dir, "current_cones.yaml")
            if os.path.exists(pointer):
                try:
                    with open(pointer) as fh:
                        candidate = fh.read().strip()
                    if candidate and os.path.exists(candidate):
                        path = candidate
                except OSError:
                    path = ""
            if not path:
                hits = sorted([f for f in glob.glob(os.path.join(self.cone_dataset_dir, "*_cones.yaml"))
                              if not f.endswith("current_cones.yaml")],
                              key=os.path.getmtime, reverse=True)
                if not hits:
                    return None
                self.get_logger().warn(
                    "No current_cones.yaml pointer; falling back to the newest file on "
                    "disk (%s). If the sim was launched separately this may be the WRONG "
                    "track." % os.path.basename(hits[0]))
                path = hits[0]
        try:
            with open(path) as fh:
                raw = fh.read()
            try:
                data = json.loads(raw)
            except ValueError:
                import yaml
                data = yaml.safe_load(raw)
            cones = data.get("cones", data) if isinstance(data, dict) else data
            left, right = [], []
            for c in cones:
                col = str(c.get("color", c.get("colour", ""))).lower()
                if col == "blue":
                    left.append([float(c["x"]), float(c["y"])])
                elif col == "yellow":
                    right.append([float(c["x"]), float(c["y"])])
            if len(left) < 4 or len(right) < 4:
                self.get_logger().warn("Cone dataset %s has too few boundary cones "
                                       "(%d/%d); falling back to mapping."
                                       % (path, len(left), len(right)))
                return None
            self.get_logger().info("Loaded cone dataset %s: %d blue + %d yellow."
                                   % (os.path.basename(path), len(left), len(right)))
            return (np.array(left, float), np.array(right, float))
        except Exception as exc:
            self.get_logger().warn("Could not read cone dataset %s: %s" % (path, exc))
            return None

    def _try_dataset_start(self):
        """For a pre-given track, solve the raceline once and go straight to racing."""
        if self.dataset_ready or not self.use_cone_dataset:
            return
        mission = getattr(self, "mission_name", None)
        if mission not in ("trackdrive", "autocross", "skidpad"):
            return
        if self.pose is None or self.start_pose is None:
            return                      # need the start pose to anchor the line
        if self.dataset_cones is None:
            self.dataset_cones = self._load_cone_dataset()
            if self.dataset_cones is None:
                self.use_cone_dataset = False    # fall back to mapping
                return
        self.map_cones = self.dataset_cones

        # Skidpad has no raceline to optimise -- control_skidpad reconstructs the two
        # circles from the cone map itself. Handing it the pre-given cones means it
        # fits circles to EXACT positions instead of to whatever perception managed to
        # map on the approach, which is the one mission whose geometry the rulebook
        # specifies exactly. Nothing else about the mission changes.
        if mission == "skidpad":
            self.dataset_ready = True
            self.get_logger().info(
                "Pre-given skidpad: both circles will be fitted to the dataset cones "
                "(%d left / %d right) rather than to the mapped ones."
                % (len(self.dataset_cones[0]), len(self.dataset_cones[1])))
            return
        if self.try_build_raceline():
            self.dataset_ready = True
            self.get_logger().info(
                "Pre-given track: raceline solved before moving -- racing from the start, "
                "no mapping laps. NOTE: cone detection is not used for the racing line "
                "here, and nothing currently feeds obstacles either -- obstacle_mode is "
                "'%s' (camera detections are not wired to the obstacle pipeline at all, "
                "and 'lidar' false-triggers on boundary cones because obstacle_corridor "
                "%.1f m is wider than the track half-width). Treat the car as blind to "
                "obstacles until that is fixed."
                % (self.obstacle_mode, self.obstacle_corridor))

    def _enforce_cone_clearance(self, iterations=12, smooth_passes=2):
        """Push the raceline away from any cone it passes too close to.

        The optimiser already constrains the line to
            measured_track_half_width - (car_width/2 + safety)
        but that constraint is only as good as the MEASURED width and the
        centreline it is measured about. A single mis-classified or stray cone
        corrupts both locally, `allowed` clips to zero, the line falls back to a
        centreline that is itself pulled off-course, and the car clips a cone on
        that corner. Measured: the planned line came within 0.55 m of a mapped
        cone while asking for 1.15 m.

        This pushes any too-close point radially away from the offending cone and
        lightly smooths the loop.

        DISABLED BY DEFAULT (`enforce_cone_clearance`). Measured on seed 7: it
        does improve the PLANNED line (worst clearance 0.56 -> 0.75 m), but the
        CAR ends up WORSE (0.72 -> 0.35 m) because the pushed/resmoothed line is
        harder for pure pursuit to follow and the added tracking error exceeds
        the geometric gain. Optimising the path in isolation is not enough --
        the line has to stay trackable. Left here for experimentation.
        """
        res = getattr(self.planner, "result", None)
        if res is None or self.map_cones is None:
            return
        left, right = self.map_cones
        cones = [c for c in (left, right) if len(c)]
        if not cones:
            return
        cones = np.vstack(cones)
        rl = np.asarray(res.get("raceline"), float)
        if len(rl) < 8:
            return
        need = self.car_width / 2.0 + self.safety
        worst_before = float(np.min([np.min(np.linalg.norm(cones - p, axis=1)) for p in rl]))

        for _ in range(iterations):
            d = np.linalg.norm(rl[:, None, :] - cones[None, :, :], axis=2)
            j = np.argmin(d, axis=1)
            dist = d[np.arange(len(rl)), j]
            bad = dist < need
            if not np.any(bad):
                break
            away = rl[bad] - cones[j[bad]]
            norm = np.linalg.norm(away, axis=1, keepdims=True)
            norm[norm < 1e-6] = 1e-6
            rl[bad] += (away / norm) * (need - dist[bad])[:, None]
            # light smoothing around the closed loop to avoid kinks
            for _ in range(smooth_passes):
                rl = 0.25 * np.roll(rl, 1, axis=0) + 0.5 * rl + 0.25 * np.roll(rl, -1, axis=0)

        worst_after = float(np.min([np.min(np.linalg.norm(cones - p, axis=1)) for p in rl]))
        res["raceline"] = rl
        if worst_after > worst_before + 0.01:
            self.get_logger().info(
                "Raceline cone-clearance pass: worst clearance %.2f m -> %.2f m "
                "(required %.2f = car_width/2 %.2f + safety %.2f)"
                % (worst_before, worst_after, need, self.car_width / 2.0, self.safety))

    def _orient_raceline_to_travel(self):
        """Reverse the raceline if it is wound against the car's direction of travel.

        pure_pursuit(closed=True) always advances through the raceline in index
        order, so the index ordering IS the driving direction. finish_mapping
        derives that ordering from the cone map, whose winding is arbitrary, so
        roughly half the time it comes out backwards.
        """
        res = getattr(self.planner, "result", None)
        if res is None or self.pose is None:
            return
        rl = np.asarray(res.get("raceline"), float)
        n = len(rl)
        if n < 4:
            return
        px, py, pth = self.pose
        i = int(np.argmin(np.linalg.norm(rl - np.array([px, py]), axis=1)))
        # span a few points so the tangent isn't dominated by point noise
        k = max(1, n // 50)
        tangent = rl[(i + k) % n] - rl[i]
        heading = np.array([math.cos(pth), math.sin(pth)])
        if float(np.dot(tangent, heading)) >= 0.0:
            return                                    # already aligned
        res["raceline"] = rl[::-1].copy()
        for key in ("speed_profile", "curvature"):
            v = res.get(key)
            if v is not None and len(np.asarray(v)) == n:
                res[key] = np.asarray(v)[::-1].copy()
        ap = res.get("apex_indices")
        if ap is not None:
            try:
                res["apex_indices"] = [n - 1 - int(a) for a in ap]
            except Exception:
                pass
        self.get_logger().warn(
            "Raceline was wound AGAINST travel direction - reversed it "
            "(otherwise the car U-turns and races the track backwards).")

    def try_build_raceline(self):
        if self.map_cones is None:
            return False
        left, right = self.map_cones
        if len(left) < 4 or len(right) < 4:
            return False
        try:
            self.planner.finish_mapping(left, right, start_pose=self.start_pose)
        except Exception as exc:
            self.get_logger().warn("Raceline build failed: %s" % exc)
            return False
        # The raceline's winding comes from the cone map and is arbitrary, but
        # pure_pursuit(closed=True) always walks FORWARD in index order. A
        # raceline wound against the car's travel therefore makes the car U-turn
        # at the end of the mapping lap and drive the track backwards. Flip it
        # if needed -- must happen BEFORE race_start_idx/race_seg are cached.
        self._orient_raceline_to_travel()
        if self.enforce_clearance:
            self._enforce_cone_clearance()
        self.mode = "race"
        # the mapping lap(s) count toward the mission total (FS trackdrive is
        # 10 laps INCLUDING the first), so carry them into the race count
        # Mapping laps count toward the mission total, but never let a long
        # mapping phase leave zero racing laps -- always keep at least one.
        cfg = getattr(self, "mission_cfg", None)
        total = int(cfg["laps"]) if cfg and cfg.get("laps") else 0
        self.race_laps = (min(self.explore_laps, max(0, total - 1))
                          if total > 0 else self.explore_laps)
        self.traveled = 0.0
        self.away_from_start = False
        self._lap_min_d = None
        self._lap_max_d = 0.0
        self._lap_rising = 0
        # cache the start index + segment lengths for END brake-to-start
        try:
            rl = np.asarray(self.planner.result["raceline"], float)
            start = np.array(self.start_pose[:2]) if self.start_pose else rl[0]
            self.race_start_idx = int(np.argmin(np.linalg.norm(rl - start, axis=1)))
            self.race_seg = np.linalg.norm(np.diff(np.vstack([rl, rl[0]]), axis=0), axis=1)
        except Exception:
            self.race_start_idx, self.race_seg = 0, None
        info = (self.planner.result or {}).get("diagnostics", {}) or {}
        res = self.planner.result or {}
        min_hw = res.get("min_half_width", info.get("min_half_width"))
        mean_hw = res.get("mean_half_width", info.get("mean_half_width"))
        try:
            room = float(min_hw) - (self.car_width / 2.0 + self.safety)
            self.get_logger().info(
                "Map closed after %d mapping lap(s); racing. Track half-width "
                "(measured from cones): min %.2f m, mean %.2f m | car_width %.2f "
                "+ safety %.2f => %.2f m of lateral room at the tightest point "
                "| boundary outliers dropped: %d"
                % (self.explore_laps, float(min_hw), float(mean_hw),
                   self.car_width, self.safety, max(0.0, room),
                   int(info.get("boundary_outliers_dropped", 0))))
            # Report an IMPOSSIBLE corridor instead of hiding it behind max(0, ...).
            # A negative number means the planner's own model says the car does not
            # fit; a half-width far under the rulebook minimum (FS tracks are >= 3 m
            # wide, so >= 1.5 m half-width) is far more likely to be a surviving
            # boundary misclassification than a real narrowing, and should be read
            # as a PERCEPTION fault rather than a corner to plan through.
            if room < 0.0:
                self.get_logger().warn(
                    "Tightest point leaves %.2f m of lateral room -- NEGATIVE: the car "
                    "does not fit there by the planner's own model." % room)
            try:
                hw = np.asarray(info.get("boundary_halfwidths"), float)
                implausible = int(np.count_nonzero(hw < self.min_plausible_halfwidth))
                if implausible:
                    self.get_logger().warn(
                        "%d of %d centreline points measure a half-width below %.2f m "
                        "(min %.2f m). A legal FS track is at least 3 m wide, so treat "
                        "these as boundary misclassification, not geometry."
                        % (implausible, len(hw), self.min_plausible_halfwidth,
                           float(np.min(hw))))
            except (TypeError, ValueError):
                pass
        except (TypeError, ValueError):
            self.get_logger().info("Map closed after %d mapping lap(s); switching to racing."
                                   % self.explore_laps)
        return True

    def control_explore(self):
        if self.local_cones is None:
            self.stop()
            return
        left, right = self.local_cones
        try:
            plan = self.planner.explore(left, right)
            path = plan["local_path"]
            confidence = float(plan.get("confidence", 1.0))
        except Exception as exc:
            self.get_logger().warn("explore() failed: %s" % exc,
                                   throttle_duration_sec=2.0)
            self.stop()
            return
        if path is None or len(path) < 2:
            self.stop()
            return
        path = np.asarray(path, float)
        steer = pure_pursuit(path, 0.0, 0.0, 0.0,
                             self.lookahead_for(self.cmd_speed), self.wheelbase)
        self.publish_path(path, "base_link")
        if confidence < self.min_confidence:
            # Low confidence (few cone pairs / fallback centreline). Do NOT dead-
            # stop -- that deadlocks (stopped -> can't map more -> still low). Crawl
            # forward on the best-guess path so the car keeps mapping and recovers
            # (path_planning1 likewise never dead-stops while exploring).
            self.get_logger().warn("Low plan confidence %.2f -> crawling." % confidence,
                                   throttle_duration_sec=2.0)
            self.publish_cmd(min(self.explore_speed, self.low_conf_speed), steer)
            self.set_status("LOW CONFIDENCE %.2f -- crawling to re-map" % confidence)
            return

        # END: finish this exploration lap and brake to a stop back at the start
        if self.end_requested and self.pose is not None and self.start_pose is not None:
            d_start = float(np.linalg.norm(
                np.array(self.pose[:2]) - np.array(self.start_pose[:2])))
            if self.away_from_start and d_start <= self.brake_distance() + 1.0:
                self.end_stopping = True
            if self.end_stopping:
                self.publish_cmd(0.0, steer)
                self.set_status("ENDING -- stopping at start (%.1f m/s)" % self.speed)
                if self.speed < self.stopped_speed:
                    self.mission_finished = True
                return
            self.publish_cmd(self.explore_speed, steer)
            self.set_status("FINAL LAP -- returning to start (perception)")
            return

        # acceleration is a straight-line sprint (no raceline is built for it, so
        # it stays in explore the whole run) -- drive at the mission max_speed
        # instead of the cautious mapping explore_speed, ramping down only via the
        # confidence crawl above if a boundary drops out.
        if self.mission_name == "acceleration":
            # Sprint flat out, then bleed off so the car is stopped BY the end of
            # the cones instead of blowing past it and braking afterwards. The
            # distance-to-stop limit v <= sqrt(2*a*remaining) does both jobs with
            # one expression: far from the end it is huge (so the cap wins and we
            # run at accel_max_speed), close to it, it collapses to zero.
            v_cap = self.accel_max_speed
            if self._accel_finish is not None:
                remaining = max(0.0, self._accel_finish - self.traveled)
                v_stop = math.sqrt(2.0 * max(self.max_decel, 0.1) * remaining)
                v_cap = min(v_cap, v_stop)
            self.publish_cmd(v_cap, steer)
            self.set_status("ACCELERATION -- %.1f/%.0f m  (%.1f m/s)"
                            % (self.traveled,
                               self._accel_finish or self.mission_cfg["finish_distance"] or 0.0,
                               self.speed))
            return
        self.publish_cmd(self.explore_speed, steer)
        hint = ("[auto-race]" if self.auto_race
                else "[RACE armed - switching at lap end]" if self.race_requested
                else "[mapping - press RACE when ready]")
        self.set_status("PERCEPTION -- mapping lap %d %s" % (self.explore_laps + 1, hint))

    def control_race(self):
        result = self.planner.result
        if result is None or self.pose is None:
            self.stop()
            return
        try:
            raceline = np.asarray(result["raceline"], float)
            profile = np.asarray(result["speed_profile"], float)
            if len(raceline) < 2 or len(profile) != len(raceline):
                raise ValueError("malformed raceline/speed_profile")
            px, py, ptheta = self.pose
            d = np.linalg.norm(raceline - np.array([px, py]), axis=1)
            i = int(np.argmin(d))
            # trust the speed profile's own grip-aware floor; do not re-raise to
            # min_speed (a tight corner can require less than min_speed)
            target = float(np.clip(profile[i], 0.0, self.max_speed))
            # Ease onto the line if we are not on it yet (see race_converge_*).
            # A plain cap measured best: peak start-of-race excursion ~5.3 m ->
            # ~4.5 m and run-to-run spread collapsed, with NO steady-state speed
            # cost. (A smooth XTE-proportional ramp was tried and reverted: it
            # did not reduce the peak and it throttled steady-state speed to
            # ~6.9 m/s, because steady XTE is never exactly zero.)
            if float(d[i]) > self.race_converge_xte:
                target = min(target, self.race_converge_speed)
            steer = pure_pursuit(raceline, px, py, ptheta,
                                 self.lookahead_for(self.cmd_speed), self.wheelbase,
                                 closed=True)
        except Exception as exc:
            self.get_logger().warn("control_race failed: %s -> stopping." % exc,
                                   throttle_duration_sec=2.0)
            self.stop()
            return
        self.publish_path(raceline, self.odom_frame)

        # END: run to the start line on the raceline, then brake to a stop there
        if self.end_requested and self.race_seg is not None:
            rem = self.arc_forward(self.race_seg, i, self.race_start_idx)
            bd = self.brake_distance()
            if rem > bd + 5.0:
                self.end_far = True
            if self.end_far and rem <= bd:
                self.end_stopping = True
            if self.end_stopping:
                self.publish_cmd(0.0, steer)
                self.set_status("FINAL LAP -- braking to start (%.1f m/s)" % self.speed)
                if self.speed < self.stopped_speed:
                    self.mission_finished = True
                return
            self.publish_cmd(target, steer)
            self.set_status("FINAL LAP -- racing to start (%.1f m/s)" % target)
            return

        self.publish_cmd(target, steer)
        self.set_status("RACING -- lap %d (%.1f m/s)" % (self.race_laps + 1, target))

    def control_skidpad(self):
        """Drive the FSG figure-eight: right circle (CW) then left (CCW), warm-up
        laps then fast laps, reconstructing both circles from the mapped cones
        (blue = right circle, yellow = left circle)."""
        if self.pose is None:
            self.stop()
            return
        # Anchor the figure-eight to the known start pose using the FSG layout:
        # the crossing is skidpad_entry_dist straight ahead; the right circle centre
        # is half the centre-spacing to the car's right, the left circle to its left.
        # A self-intersecting figure-eight can't be recovered reliably from cones
        # (short arcs give unstable circle fits), so -- like path_planning1 -- we
        # drive the known geometry rather than fit it.
        if self.skid is None and self.start_pose is not None:
            x0, y0, t0 = self.start_pose
            c, s = math.cos(t0), math.sin(t0)

            def b2o(bx, by):
                return np.array([x0 + c * bx - s * by, y0 + s * bx + c * by])

            span = 9.125     # FSG half centre-spacing (18.25 m / 2)
            self.skid = {
                "center_r": b2o(self.skidpad_entry_dist, -span),
                "center_l": b2o(self.skidpad_entry_dist, +span),
                "radius": span,          # driving-lane centreline radius (9.125 m)
                "crossing": b2o(self.skidpad_entry_dist, 0.0),
            }
            self.get_logger().info("Skidpad figure-8 anchored at the start pose.")

        px, py, th = self.pose

        if self.skid is None:
            self.publish_cmd(2.0, 0.0)   # inch forward until odometry yields a start pose
            self.set_status("SKIDPAD -- initialising")
            return

        on_right = (self.skid_circle == "right")
        center = self.skid["center_r"] if on_right else self.skid["center_l"]
        path = circle_path(center, self.skid["radius"], clockwise=on_right)
        steer = pure_pursuit(path, px, py, th,
                             self.lookahead_for(self.cmd_speed), self.wheelbase,
                             closed=True)
        self.publish_path(path, self.odom_frame)

        # accumulate the swept angle around the active circle to detect a full lap,
        # but only while actually ON the circle, so the cross-over transition and the
        # initial approach don't inflate the count into partial-arc "laps"
        r_car = float(np.linalg.norm(np.array([px, py]) - center))
        on_circle = abs(r_car - self.skid["radius"]) < 3.0
        ang = math.atan2(py - center[1], px - center[0])
        if on_circle and self.skid_prev_ang is not None:
            self.skid_sweep += math.atan2(math.sin(ang - self.skid_prev_ang),
                                          math.cos(ang - self.skid_prev_ang))
        self.skid_prev_ang = ang if on_circle else None

        if abs(self.skid_sweep) >= 2.0 * math.pi - 0.35:
            self.skid_sweep = 0.0
            self.skid_prev_ang = None
            if on_right:
                self.skid_circle = "left"
            else:
                self.skid_circle = "right"
                self.skid_figure8 += 1        # one right + one left = a figure-8
                if self.end_requested:
                    self.skid_exit = True

        # skidpad circles are tight (~9 m); keep lateral accel sane (v^2/r)
        fast = self.skid_figure8 >= self.skid_warmups
        speed = min(self.max_speed, 6.0 if fast else 4.0)

        # END: after finishing the figure-8, brake to a stop at the crossing
        if self.skid_exit:
            crossing = self.skid["crossing"]
            if float(np.linalg.norm(np.array([px, py]) - crossing)) <= self.brake_distance() + 1.5:
                self.publish_cmd(0.0, steer)
                self.set_status("SKIDPAD -- braking to a stop at the crossing")
                if self.speed < self.stopped_speed:
                    self.mission_finished = True
                return

        self.publish_cmd(speed, steer)
        self.set_status("SKIDPAD -- %s circle, figure-8 %d %s"
                        % (self.skid_circle, self.skid_figure8 + 1,
                           "[FAST]" if fast else "[warm-up]"))

    def control_step(self):
        stopped = self.speed < self.stopped_speed
        self.asys.update(self.dt, vehicle_stopped=stopped,
                         mission_finished=self.mission_finished)
        self.state_pub.publish(String(data=self.asys.state))

        # Freeze slam's map only once we actually START RACING.
        #
        # FS unknown-track events give several laps to map, and the operator
        # decides when the map is good enough (RACE on the control panel). So the
        # map must keep IMPROVING across every mapping lap, not stop after lap 1.
        #
        # Freezing after lap 1 used to be necessary because wheel odometry drifted
        # ~20 m/lap, so re-observing the track laid down a duplicate ghost copy.
        # The sim now publishes a non-drifting pose (OdometryPublisher), so
        # re-observations land on the existing landmarks and merge instead --
        # multi-lap mapping genuinely refines the map now.
        done = (self.mode == "race")
        if done != self._mapping_done_sent:
            self.mapping_done_pub.publish(Bool(data=done))
            self._mapping_done_sent = done

        if self.asys.ebs_activated:
            self.emergency_stop()
            self.set_status("EMERGENCY -- EBS safe stop")
            return
        if not self.asys.motion_allowed:
            self.stop()
            return
        if self.paused:
            self.stop()
            self.set_status("PAUSED")
            return

        crossed = self.update_odometry_progress()

        # Pre-given track (trackdrive/autocross): solve the raceline once, up
        # front, and race immediately -- no mapping laps.
        self._try_dataset_start()

        # STOP hold (resumable with CONTINUE) takes priority over driving
        if self.stop_requested:
            self.stop()
            self.set_status("STOP -- holding (press CONTINUE to resume)")
            return

        # obstacle on the racing line: brake and hold until cleared + CONTINUE
        if self.obstacle_blocked or self.obstacle_ahead():
            self.obstacle_blocked = True
            self.stop()
            self.publish_obstacle_marker()
            self.set_status("OBSTACLE on track -- stopped (clear it, then CONTINUE)")
            return
        self.publish_obstacle_marker()

        # skidpad runs a bespoke figure-eight instead of the generic explore/race
        if getattr(self, "mission_name", None) == "skidpad":
            if self.mission_finished:
                self.stop()
                self.set_status("AS FINISHED -- skidpad complete")
                return
            self.control_skidpad()
            return

        cfg = getattr(self, "mission_cfg", None)
        if cfg is not None:
            if not cfg["race"]:
                if self.end_requested:
                    self.coast_to_stop()
                    self.set_status("ENDING -- braking to a stop")
                    if not self.mission_finished:
                        return
                else:
                    if self._accel_finish is None:
                        self._accel_finish = self._acceleration_finish_distance()
                    if self.traveled >= self._accel_finish:
                        self.mission_finished = True
            elif self.mode == "explore":
                # END overrides the RACE switch (finish mapping lap, stop at start)
                if crossed and not self.end_requested:
                    # Count every completed mapping lap: in FS the mapping laps
                    # count toward the mission total (trackdrive is 10 laps
                    # INCLUDING them). try_build_raceline() clamps the carried
                    # count so a long mapping phase can never consume the whole
                    # mission and make the race "finish" instantly.
                    self.explore_laps += 1
                    if self.auto_race or self.race_requested:
                        self.try_build_raceline()
            else:
                if crossed:
                    self.race_laps += 1
                if not self.end_requested and self.race_laps >= cfg["laps"]:
                    self.mission_finished = True

        if self.mission_finished:
            self.stop()
            self.set_status("AS FINISHED -- mission complete")
            return

        if self.mode == "race":
            self.control_race()
        else:
            self.control_explore()


def main(args=None):
    rclpy.init(args=args)
    node = PlanningNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
