"""Keyboard control panel for the FSD autonomy stack.

A tiny terminal UI that maps single keypresses to the /as/* and /planning/*
command topics -- the ROS equivalent of the pygame viewer's keyboard controls
from the original path_planning1 project. Run it in its own terminal:

    ros2 run fsd_bringup control_panel

For a clickable on-screen version (buttons + the same keys) run the GUI instead:

    ros2 run fsd_bringup control_gui

Keys (case-insensitive):
    A  ASMS on/off (toggle)        S  STOP  (hold; resume with CONTINUE)
    G  GO                          C  CONTINUE (resume STOP / cleared obstacle)
    M  RACE (switch on next lap)   O  drop OBSTACLE a few m ahead of the car
    F  END  (final lap -> stop)    X  clear the manual obstacle
    E  EMERGENCY (EBS)             P  PAUSE on/off (toggle)
    R  RESET planning state        Q / Ctrl-C  quit
    1/2/3/4  MISSION select: acceleration / skidpad / autocross / trackdrive
    D  OBSTACLE detection mode: cycle  manual -> lidar -> both -> off
"""

import sys
import termios
import threading
import tty

import rclpy

from fsd_bringup.commands import CommandPublisher


HELP = __doc__


class ControlPanel(CommandPublisher):
    """Keyboard front-end: maps single keys onto the shared command actions."""

    def __init__(self):
        super().__init__("control_panel")
        # key -> bound action method (all defined on CommandPublisher)
        self._keys = {
            "a": self.toggle_asms,
            "g": self.go,
            "m": self.race,
            "f": self.end,
            "s": self.stop,
            "c": self.continue_,
            "o": self.drop_obstacle,
            "x": self.clear_obstacle,
            "e": self.emergency,
            "r": self.reset,
            "p": self.toggle_pause,
            "d": self.cycle_obstacle_mode,
        }

    def on_key(self, key):
        action = self._keys.get(key)
        if action is not None:
            return action()
        return self.select_mission_key(key)


def main(args=None):
    rclpy.init(args=args)
    node = ControlPanel()
    spin = threading.Thread(target=rclpy.spin, args=(node,), daemon=True)
    spin.start()

    print(HELP)
    settings = termios.tcgetattr(sys.stdin)
    try:
        tty.setcbreak(sys.stdin.fileno())
        while rclpy.ok():
            key = sys.stdin.read(1).lower()
            if key in ("q", "\x03"):   # q or Ctrl-C
                break
            action = node.on_key(key)
            if action is not None:
                print("[%-11s | %-12s | obs:%-6s] %-28s -> %s"
                      % (node.state, node.sel_mission,
                         node.obs_mode, node.status[:28], action))
    except (KeyboardInterrupt, EOFError):
        pass
    finally:
        termios.tcsetattr(sys.stdin, termios.TCSADRAIN, settings)
        rclpy.shutdown()


if __name__ == "__main__":
    main()
