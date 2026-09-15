"""On-screen telemetry HUD for the FS simulator.

A small always-on-top window that shows the live AS state, speed, lap timing,
cone hits (DOO), and off-course flag while the car drives. It subscribes to the
planner's /as/state, the simulator's /odometry/wheels and /cmd_vel, and the
track_monitor's /validation/* topics. Any topic that is not being published
shows as a dash, so the HUD is useful with or without the planner running.

Needs python3-tk:  sudo apt install python3-tk
"""

import math
import tkinter as tk

import rclpy
from rclpy.node import Node

from nav_msgs.msg import Odometry
from geometry_msgs.msg import Twist
from std_msgs.msg import String, Int32, Float32, Bool


STATE_COLORS = {
    "AS Off": "#888888",
    "AS Ready": "#e6c84b",
    "AS Driving": "#3fbf5f",
    "AS Emergency": "#e0533d",
    "AS Finished": "#4aa3ff",
}


class HudNode(Node):
    def __init__(self):
        super().__init__("hud")
        self.state = "-"
        self.speed = None
        self.cmd_speed = None
        self.lap_count = None
        self.last_lap = None
        self.best_lap = None
        self.cones_hit = None
        self.off_course = None

        self.create_subscription(String, "/as/state", self._on_state, 10)
        self.create_subscription(Odometry, "/odometry/wheels", self._on_odom, 20)
        self.create_subscription(Twist, "/cmd_vel", self._on_cmd, 10)
        self.create_subscription(Int32, "/validation/lap_count", self._on_laps, 10)
        self.create_subscription(Float32, "/validation/lap_time", self._on_lap_time, 10)
        self.create_subscription(Int32, "/validation/cones_hit", self._on_hit, 10)
        self.create_subscription(Bool, "/validation/off_course", self._on_off, 10)

    def _on_state(self, msg):
        self.state = msg.data

    def _on_odom(self, msg):
        v = msg.twist.twist.linear
        self.speed = math.hypot(v.x, v.y)

    def _on_cmd(self, msg):
        self.cmd_speed = msg.linear.x

    def _on_laps(self, msg):
        self.lap_count = msg.data

    def _on_lap_time(self, msg):
        self.last_lap = msg.data
        if self.best_lap is None or msg.data < self.best_lap:
            self.best_lap = msg.data

    def _on_hit(self, msg):
        self.cones_hit = msg.data

    def _on_off(self, msg):
        self.off_course = msg.data


def _fmt(value, unit="", digits=1):
    if value is None:
        return "-"
    if isinstance(value, float):
        return f"{value:.{digits}f}{unit}"
    return f"{value}{unit}"


class Hud:
    def __init__(self, node):
        self.node = node
        self.root = tk.Tk()
        self.root.title("FSD Telemetry")
        self.root.configure(bg="#1b1d23")
        self.root.attributes("-topmost", True)
        self.root.geometry("300x340")

        self._state = self._big("AS STATE", "#888888")
        self._speed = self._big("SPEED  m/s", "#dfe3ea")
        self._rows = {}
        for label in ("cmd m/s", "lap", "last lap", "best lap", "cones hit", "off course"):
            self._rows[label] = self._row(label)

        self.root.after(100, self._tick)

    def _big(self, title, color):
        tk.Label(self.root, text=title, fg="#8a909c", bg="#1b1d23",
                 font=("DejaVu Sans", 10)).pack(anchor="w", padx=12, pady=(8, 0))
        val = tk.Label(self.root, text="-", fg=color, bg="#1b1d23",
                       font=("DejaVu Sans", 26, "bold"))
        val.pack(anchor="w", padx=12)
        return val

    def _row(self, label):
        frame = tk.Frame(self.root, bg="#1b1d23")
        frame.pack(fill="x", padx=12, pady=1)
        tk.Label(frame, text=label, fg="#8a909c", bg="#1b1d23",
                 font=("DejaVu Sans", 11), width=12, anchor="w").pack(side="left")
        val = tk.Label(frame, text="-", fg="#dfe3ea", bg="#1b1d23",
                       font=("DejaVu Sans", 13, "bold"), anchor="e")
        val.pack(side="right")
        return val

    def _tick(self):
        rclpy.spin_once(self.node, timeout_sec=0.0)
        n = self.node
        self._state.config(text=n.state or "-",
                            fg=STATE_COLORS.get(n.state, "#dfe3ea"))
        self._speed.config(text=_fmt(n.speed))
        self._rows["cmd m/s"].config(text=_fmt(n.cmd_speed))
        self._rows["lap"].config(text=_fmt(n.lap_count))
        self._rows["last lap"].config(text=_fmt(n.last_lap, " s", 2))
        self._rows["best lap"].config(text=_fmt(n.best_lap, " s", 2))
        self._rows["cones hit"].config(
            text=_fmt(n.cones_hit),
            fg="#e0533d" if (n.cones_hit or 0) > 0 else "#dfe3ea")
        self._rows["off course"].config(
            text=("YES" if n.off_course else "no") if n.off_course is not None else "-",
            fg="#e0533d" if n.off_course else "#3fbf5f")
        self.root.after(100, self._tick)

    def run(self):
        self.root.mainloop()


def main(args=None):
    rclpy.init(args=args)
    node = HudNode()
    hud = Hud(node)
    try:
        hud.run()
    except (KeyboardInterrupt, tk.TclError):
        pass
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()
