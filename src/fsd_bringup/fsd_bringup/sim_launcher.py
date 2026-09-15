"""Owns the simulator + autonomy-stack lifecycle so a mode switch loads that
mode's OWN track (its own cone dataset) instead of running the new planner mode
on the old track's cones.

`path_planning1` rebuilt the track in-process when you changed mission; the
Gazebo world is generated at launch, so the robust equivalent is to relaunch the
sim + stack for the chosen `track_type`/`mission`. `SimLauncher` does exactly
that: tear down whatever sim/stack is running, then bring up a fresh pair for the
mode. The control GUI drives it from its mission tabs.
"""

import os
import subprocess
import threading
import time

from ament_index_python.packages import get_package_share_directory

# mission name -> sim track_type. The simulator only generates
# trackdrive/test_trackdrive/skidpad/acceleration; autocross is an unknown-track
# sprint like trackdrive, so it runs the planner's `autocross` mission on a
# generated trackdrive circuit.
MODE_TRACK = {
    "acceleration": "acceleration",
    "skidpad": "skidpad",
    "autocross": "trackdrive",
    "trackdrive": "trackdrive",
}

# Every node installed in THIS workspace, matched by its install prefix. Enumerating
# node names does not work: the list silently goes stale the moment a new node is
# added, and a surviving node keeps publishing into the next run. That has now bitten
# three times -- a leftover planning_node fighting on /cmd_vel, leftover track_monitors
# inflating lap counts, and (worst) 8 actuator_plants + 10 controllers + 4 odom_degraders
# accumulated across experiments, which quietly corrupted a whole afternoon of results.
# Deriving the pattern from the install path catches every node without maintenance.
_WORKSPACE_INSTALL = os.path.join(
    os.path.dirname(os.path.dirname(os.path.dirname(os.path.dirname(
        os.path.abspath(__file__))))), "")

# process-name fragments that make up a running sim + stack (NOT the GUI itself)
_SIM_STACK_PATTERNS = [
    "sim_autonomy.launch.py", "sim.launch.py",
    "gz sim -r", "gz_tools_vendor/bin/gz sim",
    "ros_gz_bridge/parameter_bridge", "robot_state_publisher",
    "lib/fsd_planning/planning_node", "lib/my_detection_package/yolo_node",
    "lib/my_detection_package/slam_node", "lib/my_detection_package/display_node",
    "lib/fsd_bringup/sim_signals", "lib/fsd_bringup/viz_node",
    "lib/fsd_bringup/control_metrics", "rviz2 -d",
    # the validation nodes are part of the sim, not the GUI: a surviving
    # track_monitor keeps publishing lap counts into the NEXT run (laps counted
    # 2 -> 5 -> 8 across three identical runs, with negative lap times once the
    # sim clock restarted behind it).
    "lib/simulator/track_monitor", "lib/simulator/hud",
    # catch-all for anything this workspace installed, including nodes added later
    "TOR27_dv/install/",
]


def _best_model_path():
    share = get_package_share_directory("my_detection_package")
    return os.path.join(share, "best.pt")


class SimLauncher:
    def __init__(self, headless=True, render_mode="high", launch_rviz=True,
                 log_dir=None):
        self.headless = headless
        self.render_mode = render_mode
        self.launch_rviz = launch_rviz
        self.mode = None
        self._procs = []
        self._lock = threading.Lock()
        self.log_dir = log_dir or os.path.expanduser("~/.ros/tor27_sim")
        os.makedirs(self.log_dir, exist_ok=True)

    # ── teardown ──────────────────────────────────────────────────────────
    def shutdown(self, settle=4.0):
        """Kill the running sim + stack (leaves this process / the GUI alone).

        Tear-down has to actually FINISH before the next world is spawned. A
        half-dead Gazebo still holds its transport topics, so a relaunch that
        races it comes up with no /clock and the new sim never starts -- which is
        why switching mission tabs sometimes left a dead simulator. So: signal,
        then WAIT until the processes are really gone (bounded), escalating to
        SIGKILL, and finally bounce the ROS daemon so discovery does not carry
        stale endpoints from the old world into the new one.
        """
        with self._lock:
            for sig in ("-TERM", "-KILL"):
                for pat in _SIM_STACK_PATTERNS:
                    subprocess.run(["pkill", sig, "-f", pat],
                                   stderr=subprocess.DEVNULL, stdout=subprocess.DEVNULL)
                # wait for them to actually exit before escalating
                deadline = time.time() + settle / 2.0
                while time.time() < deadline:
                    alive = any(
                        subprocess.run(["pgrep", "-f", pat],
                                       stdout=subprocess.DEVNULL,
                                       stderr=subprocess.DEVNULL).returncode == 0
                        for pat in ("gz sim -r", "lib/fsd_planning/planning_node"))
                    if not alive:
                        break
                    time.sleep(0.25)
            # stale discovery state is as fatal as a stale process
            for arg in ("stop", "start"):
                subprocess.run(["ros2", "daemon", arg],
                               stderr=subprocess.DEVNULL, stdout=subprocess.DEVNULL)
            self._procs = []
            self.mode = None

    # ── bring up a mode ───────────────────────────────────────────────────
    def launch(self, mode):
        """Relaunch the sim + stack for `mode` (acceleration|skidpad|autocross|
        trackdrive). Non-blocking; the stack self-waits for the sim clock."""
        track = MODE_TRACK.get(mode)
        if track is None:
            raise ValueError("unknown mode %r" % mode)
        self.shutdown()          # blocks until the old world is really gone
        time.sleep(1.0)          # small extra margin for the OS to release ports

        model = _best_model_path()
        gz_log = open(os.path.join(self.log_dir, "gazebo.log"), "w")
        stack_log = open(os.path.join(self.log_dir, "stack.log"), "w")

        with self._lock:
            # 1) Gazebo for this mode's track (its own cone dataset)
            sim = subprocess.Popen(
                ["ros2", "launch", "simulator", "sim.launch.py",
                 "track_type:=%s" % track,
                 "gz_headless:=%s" % ("true" if self.headless else "false"),
                 "render_mode:=%s" % self.render_mode],
                stdout=gz_log, stderr=subprocess.STDOUT,
                preexec_fn=os.setsid)
            # 2) the autonomy stack — self-wait for /clock, then launch. control_gui
            #    is false: THIS process is the GUI, don't spawn another.
            stack_cmd = (
                "for i in $(seq 1 40); do "
                "  timeout 2 ros2 topic echo /clock --once >/dev/null 2>&1 && break; "
                "  sleep 2; done; "
                "exec ros2 launch fsd_bringup sim_autonomy.launch.py "
                "mission:=%s model_path:=%s control_gui:=false launch_rviz:=%s "
                # the GUI is the operator: it drives ASMS/GO/RACE, so the sim must
                # NOT auto-arm or auto-race -- the car waits for the buttons.
                "auto_arm:=false auto_race:=false"
                % (mode, model, "true" if self.launch_rviz else "false"))
            stack = subprocess.Popen(
                ["bash", "-lc", stack_cmd],
                stdout=stack_log, stderr=subprocess.STDOUT,
                preexec_fn=os.setsid)
            self._procs = [sim, stack]
            self.mode = mode
        return mode


def main(args=None):
    """CLI: `ros2 run fsd_bringup sim_launcher <mode>` — bring up one mode."""
    import sys
    mode = sys.argv[1] if len(sys.argv) > 1 else "trackdrive"
    launcher = SimLauncher()
    print("launching %s ... (sim + stack; logs in %s)" % (mode, launcher.log_dir))
    launcher.launch(mode)
    print("launched. Ctrl-C here does NOT stop the sim; use the GUI or pkill.")


if __name__ == "__main__":
    main()
