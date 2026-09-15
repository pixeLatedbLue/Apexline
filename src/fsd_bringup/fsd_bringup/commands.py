"""Shared control-command layer for the FSD autonomy stack.

`CommandPublisher` owns the full set of `/as/*` and `/planning/*` command
publishers plus the small amount of UI-side state (AS state, planning status,
selected mission, obstacle mode, ASMS/pause toggles) and subscribes to
`/as/state` + `/planning/status` for live feedback.

Both the keyboard `control_panel` and the Tkinter `control_gui` build on this
so the two front-ends share one implementation and stay in sync. Each action
method performs the publish and returns a short human-readable string
describing what it did (handy for logging / status lines).
"""

import rclpy
from rclpy.node import Node

from geometry_msgs.msg import PointStamped
from std_msgs.msg import Bool, String

MISSIONS = {"1": "acceleration", "2": "skidpad",
            "3": "autocross", "4": "trackdrive"}
OBSTACLE_MODES = ["manual", "lidar", "both", "off"]


class CommandPublisher(Node):
    """A ROS node exposing every autonomy control action as a method."""

    def __init__(self, node_name):
        super().__init__(node_name)
        # how far ahead of the car the OBSTACLE action drops a point (base_link m)
        self.declare_parameter("obstacle_ahead_dist", 8.0)
        self.obstacle_ahead_dist = float(
            self.get_parameter("obstacle_ahead_dist").value)

        def pub(topic, typ=Bool):
            return self.create_publisher(typ, topic, 10)

        self.p_asms = pub("/as/asms_on")
        self.p_go = pub("/as/go")
        self.p_race = pub("/as/race")
        self.p_end = pub("/as/end")
        self.p_stop = pub("/as/stop")
        self.p_continue = pub("/as/continue")
        self.p_emergency = pub("/as/emergency")
        self.p_reset = pub("/as/reset")
        self.p_pause = pub("/as/pause")
        self.p_obstacle = pub("/planning/obstacle", PointStamped)
        self.p_clear = pub("/planning/clear_obstacle")
        self.p_mission = pub("/as/mission_select", String)
        self.p_obs_mode = pub("/planning/obstacle_mode", String)

        # UI-side state
        self.asms_on = False
        self.paused = False
        self.state = "?"
        self.status = ""
        self.sel_mission = "-"
        self.obs_idx = 0

        self.create_subscription(String, "/as/state", self._on_state, 10)
        self.create_subscription(String, "/planning/status", self._on_status, 10)

    # ── feedback ─────────────────────────────────────────────────────────
    def _on_state(self, msg):
        self.state = msg.data

    def _on_status(self, msg):
        self.status = msg.data

    @property
    def obs_mode(self):
        return OBSTACLE_MODES[self.obs_idx]

    # ── actions (each returns a short description) ────────────────────────
    @staticmethod
    def _true(publisher):
        publisher.publish(Bool(data=True))

    def toggle_asms(self):
        self.asms_on = not self.asms_on
        self.p_asms.publish(Bool(data=self.asms_on))
        return "ASMS %s" % ("ON" if self.asms_on else "OFF")

    def go(self):
        self._true(self.p_go); return "GO"

    def race(self):
        self._true(self.p_race); return "RACE armed"

    def end(self):
        self._true(self.p_end); return "END (final lap)"

    def stop(self):
        self._true(self.p_stop); return "STOP"

    def continue_(self):
        self._true(self.p_continue); return "CONTINUE"

    def emergency(self):
        self._true(self.p_emergency); return "EMERGENCY"

    def reset(self):
        self._true(self.p_reset); return "RESET"

    def toggle_pause(self):
        self.paused = not self.paused
        self.p_pause.publish(Bool(data=self.paused))
        return "PAUSE %s" % ("ON" if self.paused else "OFF")

    def drop_obstacle(self):
        pt = PointStamped()
        pt.header.frame_id = "base_link"
        pt.header.stamp = self.get_clock().now().to_msg()
        pt.point.x = self.obstacle_ahead_dist
        pt.point.y = 0.0
        self.p_obstacle.publish(pt)
        return "OBSTACLE dropped %.0fm ahead" % self.obstacle_ahead_dist

    def clear_obstacle(self):
        self._true(self.p_clear); return "obstacle cleared"

    def select_mission(self, name):
        self.sel_mission = name
        self.p_mission.publish(String(data=name))
        return "MISSION -> %s" % name

    def select_mission_key(self, key):
        if key not in MISSIONS:
            return None
        return self.select_mission(MISSIONS[key])

    def cycle_obstacle_mode(self):
        self.obs_idx = (self.obs_idx + 1) % len(OBSTACLE_MODES)
        self.p_obs_mode.publish(String(data=self.obs_mode))
        return "OBSTACLE MODE -> %s" % self.obs_mode
