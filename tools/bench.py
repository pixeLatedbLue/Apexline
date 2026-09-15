#!/usr/bin/env python3
"""Repeatable mission benchmark: launches the sim + stack, scores the run against
the generated ground-truth cones, tears everything down, repeats.

Why this exists
---------------
Single runs do not settle anything here. On a FIXED seed an identical configuration
has measured 6% then 20% off-track, because the seed pins the TRACK but not YOLO
timing, the mapping lap, or the resulting raceline. Any A/B done on one run per
config is reading noise. So: N runs per config, and report the spread, not a number.

It also enforces a hard teardown between runs. A surviving `planning_node` keeps
publishing /cmd_vel and fights the next run's planner, which has already produced
several convincing phantom bugs (a car that "wouldn't move", a 300 m/s odometry
spike, a 42 m/s instability). Every one of those vanished once teardown actually
killed the nodes.

Usage
-----
    python3 tools/bench.py --mission trackdrive --runs 3
    python3 tools/bench.py --mission acceleration --track acceleration --duration 90
    python3 tools/bench.py --mission trackdrive --seed 7 --set accel_max_speed:=15.0

The headline metric is DOO (cone strikes). Cones are non-colliding by design, so
track_monitor scores a strike geometrically: the car's centre passing within
`cone_hit_radius` (0.9 m ~= car half-width + cone radius) of a ground-truth cone.
"""

from __future__ import annotations

import argparse
import os
import statistics
import subprocess
import sys
import time

# one source of truth for "what makes up a running sim + stack"
try:
    from fsd_bringup.sim_launcher import _SIM_STACK_PATTERNS
except ImportError:                                    # not sourced yet
    _SIM_STACK_PATTERNS = ["gz sim -r", "sim_autonomy.launch.py", "sim.launch.py",
                           "parameter_bridge", "planning_node", "yolo_node"]

RECORDER = os.path.join(os.path.dirname(os.path.abspath(__file__)), "bench_record.py")


def _ancestors():
    """PIDs of this process and everything that spawned it.

    The kill patterns match the workspace install prefix, which also appears in the
    command line of whatever shell sourced setup.zsh to launch this script -- so a
    naive pkill takes out its own parent and the run dies mid-benchmark. Never kill
    upward.
    """
    keep, pid = set(), os.getpid()
    while pid and pid > 1 and pid not in keep:
        keep.add(pid)
        try:
            with open("/proc/%d/stat" % pid) as fh:
                pid = int(fh.read().rsplit(")", 1)[1].split()[1])
        except (OSError, IndexError, ValueError):
            break
    return keep


def teardown(settle=4.0):
    """SIGTERM -> wait -> SIGKILL -> bounce the ROS daemon. Bounded and complete."""
    protected = _ancestors()
    for sig in ("-TERM", "-KILL"):
        for pat in _SIM_STACK_PATTERNS + ["bench_record.py"]:
            found = subprocess.run(["pgrep", "-f", pat], capture_output=True, text=True)
            for line in found.stdout.split():
                try:
                    victim = int(line)
                except ValueError:
                    continue
                if victim in protected:
                    continue
                subprocess.run(["kill", sig, str(victim)],
                               stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        deadline = time.time() + settle / 2.0
        while time.time() < deadline:
            alive = any(subprocess.run(["pgrep", "-f", p], stdout=subprocess.DEVNULL,
                                       stderr=subprocess.DEVNULL).returncode == 0
                        for p in ("gz sim -r", "planning_node"))
            if not alive:
                break
            time.sleep(0.25)
    for arg in ("stop", "start"):
        subprocess.run(["ros2", "daemon", arg],
                       stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)


def wait_for_clock(timeout=90):
    end = time.time() + timeout
    while time.time() < end:
        if subprocess.run(["timeout", "3", "ros2", "topic", "echo", "/clock", "--once"],
                          stdout=subprocess.DEVNULL,
                          stderr=subprocess.DEVNULL).returncode == 0:
            return True
        time.sleep(2)
    return False


def one_run(args, log_dir, idx):
    teardown()
    gz = open(os.path.join(log_dir, "gz_%d.log" % idx), "w")
    stack = open(os.path.join(log_dir, "stack_%d.log" % idx), "w")
    # Namespaced per mission AND removed before the run: reusing "run_N.json"
    # across missions meant a run whose recorder never wrote silently inherited
    # the PREVIOUS mission's result (a skidpad run reported an autocross lap).
    tag = "_".join([args.mission, args.track] +
                   [a.replace(":=", "-").replace("/", "-")
                    for a in list(args.set) + list(args.sim_set)])
    out = os.path.join(log_dir, "run_%s_%d.json" % (tag, idx))
    try:
        os.remove(out)
    except FileNotFoundError:
        pass

    sim_cmd = ["ros2", "launch", "simulator", "sim.launch.py",
               "track_type:=%s" % args.track, "gz_headless:=true",
               "render_mode:=%s" % args.render, "validation:=true"]
    if args.seed is not None:
        sim_cmd.append("seed:=%d" % args.seed)
    sim_cmd += list(args.sim_set)
    sim = subprocess.Popen(sim_cmd, stdout=gz, stderr=subprocess.STDOUT,
                           preexec_fn=os.setsid)

    if not wait_for_clock():
        print("    sim never produced /clock -- skipping run", flush=True)
        teardown()
        return None

    stack_cmd = ["ros2", "launch", "fsd_bringup", "sim_autonomy.launch.py",
                 "mission:=%s" % args.mission, "launch_rviz:=false",
                 "control_gui:=false", "auto_arm:=true", "auto_race:=true"] + list(args.set)
    st = subprocess.Popen(stack_cmd, stdout=stack, stderr=subprocess.STDOUT,
                          preexec_fn=os.setsid)

    rec = subprocess.Popen([sys.executable, "-u", RECORDER, "--out", out,
                            "--duration", str(args.duration)],
                           stdout=subprocess.DEVNULL, stderr=subprocess.STDOUT)
    rec.wait(timeout=args.duration + 120)
    teardown()

    try:
        import json
        with open(out) as fh:
            result = json.load(fh)
    except (OSError, ValueError):
        print("    no result file -- the recorder did not finish", flush=True)
        return None
    if not result.get("odom_samples"):
        print("    result has no odometry -- discarding", flush=True)
        return None
    if not result.get("validation_seen"):
        print("    WARNING: track_monitor published nothing -- DOO is not trustworthy",
              flush=True)
    return result


def fmt(vals, spec="%.2f"):
    """median [min-max] -- the spread is the point, never report just a median."""
    vals = [v for v in vals if v is not None]
    if not vals:
        return "n/a"
    if len(vals) == 1:
        return spec % vals[0]
    return "%s [%s-%s]" % (spec % statistics.median(vals),
                           spec % min(vals), spec % max(vals))


def main():
    ap = argparse.ArgumentParser(description=__doc__,
                                 formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--mission", default="trackdrive",
                    choices=["trackdrive", "autocross", "acceleration", "skidpad"])
    ap.add_argument("--track", default=None,
                    help="sim track_type (defaults to the mission; autocross runs "
                         "on a trackdrive layout)")
    ap.add_argument("--seed", type=int, default=None,
                    help="fixes the TRACK only -- not the run. Still use --runs > 1.")
    ap.add_argument("--runs", type=int, default=3)
    ap.add_argument("--duration", type=float, default=200.0, help="seconds per run")
    ap.add_argument("--render", default="high")
    ap.add_argument("--set", nargs="*", default=[],
                    help="extra STACK launch args, e.g. --set control:=true car_width:=1.6")
    ap.add_argument("--sim-set", nargs="*", default=[],
                    help="extra SIM launch args, e.g. --sim-set drive_mode:=torque "
                         "(actuator_model:=physical REQUIRES this)")
    ap.add_argument("--log-dir", default=os.path.expanduser("~/.ros/tor27_bench"))
    args = ap.parse_args()
    if args.track is None:
        args.track = {"autocross": "trackdrive"}.get(args.mission, args.mission)

    os.makedirs(args.log_dir, exist_ok=True)
    print("mission=%s track=%s seed=%s runs=%d duration=%.0fs %s"
          % (args.mission, args.track, args.seed, args.runs, args.duration,
             " ".join(list(args.set) + list(args.sim_set))), flush=True)
    print("-" * 74, flush=True)

    results = []
    for i in range(args.runs):
        print("run %d/%d ..." % (i + 1, args.runs), flush=True)
        r = one_run(args, args.log_dir, i)
        if r is None:
            print("    FAILED (no result)", flush=True)
            continue
        results.append(r)
        print("    DOO %-3d | off-course %5.1f%% | laps %d | best lap %s | "
              "v_mean %.1f | %s"
              % (r["doo"], r["off_course_pct"], r["laps"],
                 ("%.1fs" % r["best_lap"]) if r["best_lap"] else "--",
                 r["v_mean"], r["status"]), flush=True)

    if not results:
        print("\nno successful runs", flush=True)
        return 1

    print("-" * 74, flush=True)
    print("AGGREGATE over %d runs   (median [min-max])" % len(results), flush=True)
    print("  DOO (cone strikes) : %s" % fmt([r["doo"] for r in results], "%.0f"), flush=True)
    print("  off-course         : %s %%" % fmt([r["off_course_pct"] for r in results]), flush=True)
    print("  laps completed     : %s" % fmt([r["laps"] for r in results], "%.0f"), flush=True)
    print("  best lap           : %s s" % fmt([r["best_lap"] for r in results]), flush=True)
    print("  mean speed         : %s m/s" % fmt([r["v_mean"] for r in results]), flush=True)
    print("  distance           : %s m" % fmt([r["distance"] for r in results], "%.0f"), flush=True)
    finished = sum(1 for r in results if "FINISH" in (r["status"] or "").upper())
    print("  finished cleanly   : %d/%d" % (finished, len(results)), flush=True)
    return 0


if __name__ == "__main__":
    sys.exit(main())
