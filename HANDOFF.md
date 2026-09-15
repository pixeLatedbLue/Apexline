# TOR27_dv — Simulator & Autonomy Handoff

**Audience: an AI agent picking this workspace up cold.** This is not a tutorial —
`README.md`, `RUNBOOK.md`, `SIM.md` and `ARCHITECTURE.md` already cover build and
run. This file carries what those cannot: *why* things are the way they are, what
the numbers currently are, and the traps that will otherwise cost you hours.

Written 2026-08-31. Everything below was measured, not estimated.

---

## 0. Read this first — the three traps

These are ranked by how much time they will waste you. All three produced
convincing, plausible, **completely fabricated** results before being caught.

### 0.1 Stale nodes silently corrupt every measurement

Killing the launch process does **not** kill the nodes — `planning_node`,
`yolo_node`, `actuator_plant`, `track_monitor` etc. have their own command lines
and survive. A leftover `planning_node` keeps publishing `/cmd_vel` and fights the
new one.

At one point in this project the graph held **8 `/actuator_plant`, 10
`/fsd_control`, 4 `/odom_degrader`, 2 `/fsd_planning`** simultaneously, with 3
publishers on `/cmd_vel`. It produced: a car that "wouldn't move" (1.9 m at
0.04 m/s), a 300 m/s odometry spike, a 42 m/s instability, and a config that had
scored 1.2% off-course scoring 83%. **All fake.**

- Teardown is now *derived*, not enumerated: it matches the workspace install
  prefix (`TOR27_dv/install/`), so every node this workspace installs is caught
  without maintenance. See `SimLauncher._SIM_STACK_PATTERNS` in
  `src/fsd_bringup/fsd_bringup/sim_launcher.py`.
- **Before trusting any A/B result:** `ros2 node list | sort | uniq -d` must be empty.

### 0.2 `pkill -f <pattern>` kills your own shell (exit 144)

The Bash tool's process cmdline contains the whole script text, so a command that
merely *mentions* `sim_autonomy.launch.py` is killed by a `pkill -f
sim_autonomy`. Symptom: exit code 144 and no output.

- Write the script in one tool call, **run it in a separate call**, and never
  mention the target process names in the calling command.
- The `[]` trick (`planning_nod[e]`) protects the pattern from itself but **not**
  from other literal occurrences elsewhere in the command.
- zsh globs unquoted brackets: `pkill -f rec[2].py` fails with `no matches found`
  and the kill silently never happens. **Always quote**: `pkill -f "rec[2].py"`.
- Process kills need `dangerouslyDisableSandbox: true`.

### 0.3 Run-to-run variance is NOT inherent

An earlier note in this project claimed huge nondeterminism (identical config
measuring 6% then 20% off-track). **That was contamination, not physics.** With a
fixed seed and a teardown that actually kills the nodes, three consecutive runs
were byte-identical: DOO 8 [8-8], off-course 1.20%, best lap 55.38 s.

A/B testing *is* viable. If your runs vary, suspect the graph before the code.

---

## 1. What this workspace is

ROS 2 **Jazzy** + Gazebo **Harmonic** (gz-sim 8), one colcon workspace, 10 packages:

| package | role |
|---|---|
| `simulator` | vendored Gazebo sim: procedural track generation, world building, validation/scoring |
| `fs_vehicle` | vehicle URDF/xacro, sensors, spawn |
| `fs_vehicle_plugins` | C++ Gazebo plugin `FsAckermannDrive` |
| `my_detection_package` | YOLO cone detection, landmark SLAM, EKF |
| `fsd_planning` | centreline, raceline, speed profile, mission state machine |
| `fsd_control` | PID + LTV-MPC, actuator plant, CAN adapter |
| `fsd_localization` | localization monitor, odometry degrader |
| `fsd_bringup` | launch files, control GUI/TUI, sim launcher |
| `fsd_drivers` | real-car sensor drivers (SBG INS) |
| `my_custom_msgs` | `Cone`, `ConeArray` |

**Environment**: zsh. `source install/setup.zsh` — **not `.bash`**.
NumPy is pinned to **1.26.4** (2.x breaks message generation; cvxpy needs 2.x and
is therefore unusable — the MPC calls OSQP directly for this reason).

---

## 2. How to run things

```bash
source /opt/ros/jazzy/setup.zsh && source install/setup.zsh

# sim (validation:=true launches the scorer — leave it on)
ros2 launch simulator sim.launch.py track_type:=trackdrive seed:=7 \
    gz_headless:=true render_mode:=high validation:=true

# autonomy stack (wait for /clock first)
ros2 launch fsd_bringup sim_autonomy.launch.py mission:=trackdrive \
    auto_arm:=true auto_race:=true

# benchmark: N runs, hard teardown, median [min-max]
python3 tools/bench.py --mission trackdrive --seed 7 --runs 3
python3 tools/bench.py --mission trackdrive --seed 7 --runs 2 \
    --set control:=true actuator_model:=physical --sim-set drive_mode:=torque

# perception scored against ground truth (needs the MAPPING path, not the dataset)
ros2 launch fsd_bringup sim_autonomy.launch.py mission:=trackdrive \
    use_cone_dataset:=false auto_race:=false auto_arm:=true
python3 tools/perception_check.py --calibrate --duration 200
```

`seed:=N` fixes the **track**, which is what makes A/B comparison possible.

---

## 3. Current measured state

Seed 7, 2+ runs each, scored by `track_monitor` against ground-truth cones.
**DOO = cone strikes** = the primary FS penalty term and the headline metric.

| configuration | DOO | off-course | best lap | speed |
|---|---|---|---|---|
| trackdrive, baseline | 8 | 1.25% | 55.38 s | 7.91 m/s |
| trackdrive, perception-built map | 9 [9-9] | 0.78% | 58.15 s | — |
| trackdrive, physical actuator | 10 [9-11] | 1.26% | 55.40 s | 7.92 m/s |
| trackdrive, degraded pose + EKF | 9 [9-9] | 1.27% | 55.38 s | 7.91 m/s |
| trackdrive, degraded pose, **no** EKF | 36 [34-37] | 75.58% | 59.08 s | 7.47 m/s |
| autocross | 8 | 1.71% | 66.84 s | 7.70 m/s |
| acceleration (78 m) | 0 | 0.00% | 18.19 s | 9.82 m/s |
| skidpad | 2-3 | 0.00% | — | 4.78 m/s |

Perception vs ground truth: **0.033 m** mean position error, **100%** precision,
97.9% recall, 99.5% colour. Build 10/10. Tests 30 passed / 0 failed / 0 skipped.

---

## 4. Non-obvious design decisions (do not "fix" these)

**Cones have no collision by default** (`cone_mode:=visual`). This is deliberate:
strikes are scored *geometrically* by `track_monitor` against the ground-truth cone
list. Switching to `static` makes every cone an immovable wall — **less** realistic,
not more. `dynamic` (knock-over) is the fidelity option.

**`use_ekf` defaults to false — but only because the sim pose is ground truth.**
Gazebo's `OdometryPublisher` reports the model's true pose, so the EKF can only add
error. Under realistic pose error it is the difference between driving and not
(DOO 36 → 9). **On the real car it must be on.** An earlier note in this project
concluded "the EKF is harmful" — that conclusion was an artefact of the test
condition and has been reversed.

**`enforce_cone_clearance` defaults to false.** It improves the *planned* line
(worst clearance 0.56 → 0.75 m) but makes the *driven* line worse (0.72 → 0.35 m):
the pushed-and-resmoothed path is harder to track and the extra tracking error more
than eats the gain.

**Boundary outliers are re-sided, not deleted.** A mis-classified cone is still
physically real; deleting it removes it from the width constraint. Deletion was
tried and measured worse (0.55 → 0.47 m); re-siding gave 0.55 → 0.74 m.

**`obstacle_mode` defaults to `manual`, and the car is effectively blind.** `lidar`
was tested and rejected on evidence: the forward corridor is 1.6 m half-width but
the track half-width is ~1.4 m, so boundary cones fall inside it and the car stops
on an empty track. The camera has **no** obstacle path at all. The planner's log
message says so explicitly — do not let it imply otherwise.

**Loop closure is disabled** after measuring that it hurt more than it helped.

---

## 5. Bugs already found and fixed — do not re-derive these

Each of these took real effort to localise. The reasoning is preserved because the
*method* transfers.

### Vehicle / drivetrain
- **Two drive plugins fighting over the same 4 joints.** Removed the stock
  `gz-sim-ackermann-steering-system`, added `OdometryPublisher`. Yaw correlation
  ~0 → 0.987.
- **Chassis mesh mounted 180° backwards** — proven from the STL (roll hoop at
  x≈+0.62, nose at x≈−0.86, while the steering hinges are at +0.79). It was also
  blocking the camera; fixing it *improved* perception.
- **No differential (locked spool).** The car achieved only ~75% of commanded yaw
  at **every** speed and steering angle. A *constant* ratio is the signature of a
  **geometric** error, not tyre slip (slip scales with lateral accel; at v=3 m/s,
  a_y was ~0.15 m/s² where slip is negligible). That reasoning is what localised
  it. Fix in `fs_ackermann_drive.cpp`:
  `yaw_rate = v·tan(δ)/L; v_left = v − yaw_rate·sep/2; v_right = v + yaw_rate·sep/2`.
  Steering gain 0.75 → 0.97–1.01.

### Planning
- **Raceline wound backwards.** `pure_pursuit(..., closed=True)`
  (`planning_node.py:36`) walks the path as `idx = (i0 + k) % n` — **index order** —
  so the winding *is* the driving direction, and the raceline optimiser has no
  reason to preserve it. On every seed tested the car U-turned at
  the end of the mapping lap and raced the circuit backwards. Fixed by
  `_orient_raceline_to_travel()`. **Lesson: whenever a closed path is followed by
  index order, assert its winding against the vehicle heading.**

### Control
- **The actuator plant tripped its own APPS/BSE interlock.** It judged the
  *post-lag channel outputs*; on every throttle→brake handoff the two
  independently-lagged channels overlap even though the controller's demand is
  strictly exclusive. Power was cut almost continuously. It now judges the
  *delivered command*, which is what a real VCU's APPS/BSE sensors report.
  Locked in by test 15 in `validate_actuator.py`.
- **Actuator channel ordering.** Rate-limit-then-lag compounds multiplicatively
  (~13× too slow). Correct order: **lag on the command, then rate-limit the
  motion**. Caught by a unit test before it reached a run.

### Perception (all three found by decomposing error into signed RANGE and BEARING)
- **Detections projected with the LATEST pose**, not the pose at the image's
  timestamp. The pipeline runs **120–260 ms** behind, so every cone was planted
  ~0.6 m down the track — and because the lag varies with inference load, the same
  cone landed differently each pass. That was the ghost source *and* the 12.9°
  bearing scatter. Fixed with a timestamped pose buffer + interpolation.
- **`camera_height` was a rounded 1.1 m**; geometric truth is
  `wheel_radius (0.2286) + camera z on chassis (0.90) = 1.1286`. Ground-plane range
  scales *directly* with it, so 2.5% off = 2.5% range error everywhere.
- **The bounding-box bottom is the cone's near RIM, not its axis** — every cone read
  one base-radius (0.114 m) too close.

Result: 0.740 m → **0.033 m**, precision 84% → **100%**.

### Scoring (`track_monitor` had never been launched — turning it on exposed all 3)
- **Odom frame assumed, not detected.** It transformed ground truth by the start
  pose, assuming odom is start-relative. gz reports **world** poses (first sample
  yaw 1.864 = the world start yaw, not 0), so the truth sat rotated 107° from the
  car → 57% off-course on a clean run.
- **Lap = proximity, not a crossing.** "Within 4.0 m of the start" missed *every*
  lap: the racing line rejoins start/finish at **4.71 m**. Now a signed
  finish-**line** crossing.
- **Distance to nearest VERTEX, not segment** — overstated by up to half the point
  spacing (0.46 m vs a true 0.25 m).

### Build / infra
- **`my_custom_msgs` build failure** was NOT missing numpy headers. It was a stale
  CMake cache from the numpy 2 → 1.26 downgrade pointing at `numpy/_core/include`
  (2.x layout). Fix: `rm -rf build/my_custom_msgs install/my_custom_msgs`.
- **`model_path` must be ABSOLUTE.** A bare `"best.pt"` resolves against the
  launching shell's CWD, so `yolo_node` died with FileNotFoundError and took
  perception with it.
- **The planner picked its cone dataset by "newest file on disk."** Killed sims
  never run their artifact cleanup, `worlds/generated/` reached **1308 files**, and
  the planner optimised a raceline for a *different track than the car was on*.
  Fixed: the sim writes `generated/current_cones.yaml` naming this run's dataset.
- **gz-transport multicast**: "Network is unreachable" kills `/clock`. Loopback
  lacks the MULTICAST flag. Durable fix: `sudo ip link set lo multicast on`.

---

## 6. Key file map

```
src/fsd_planning/fsd_planning/planning_node.py   mission state machine, lap logic,
                                                 dataset start, obstacle handling
src/fsd_planning/fsd_planning/core/
    geometry.py       curvature, speed profile (friction ellipse), width filtering
    raceline.py       minimum-curvature optimisation
    centerline.py     centreline from cone boundaries
src/fs_vehicle_plugins/src/fs_ackermann_drive.cpp   differential, torque mode,
                                                    brake bias, back-EMF ceiling
src/my_detection_package/my_detection_package/
    yolo_node.py      detection + TF-based ground projection
    slam_node.py      landmark map, pose interpolation, drift correction
    slam_ekf.py       estimation layer
src/fsd_control/fsd_control/
    actuator_plant.py latency/deadband/rate/lag, APPS-BSE, motor map
    core/mpc.py       LTV-MPC via OSQP
    core/vehicle_dynamics.py  kinematic + dynamic bicycle, understeer gradient
src/simulator/fs_validation/track_monitor.py   DOO, off-course, lap timing
src/simulator/fs_track_generator/
    world.py          SDF generation, cone modes
    ros_bridge.py     *** the RUNTIME bridge is GENERATED HERE ***
tools/bench.py, bench_record.py     regression harness
tools/perception_check.py           perception vs ground truth + --calibrate
```

⚠️ **The ROS↔GZ bridge config used at runtime is generated by
`fs_track_generator/ros_bridge.py`** — *not* `fs_vehicle/config/ros_gz_bridge.yaml`.
Editing the static file does nothing. This cost real time once.

---

## 7. Physics fidelity — what is and isn't modelled

**Modelled:** grip-limited cornering speed `v = √(μg/κ)`; a genuine **friction
ellipse** (longitudinal limit scaled by `√(1 − (a_lat/a_lat_max)²)`, so grip spent
cornering is unavailable for braking); forward/backward speed-profile passes;
dynamic bicycle model with slip angles and per-axle cornering stiffness; open
differential; motor torque map (constant-torque → constant-power); back-EMF speed
ceiling; front/rear brake bias; progressive brake curve; CAN latency, deadband,
rate limits, first-order lag; latching APPS/BSE interlock; measured perception
latency; odometry noise + distance-scaled drift.

**NOT modelled** (ranked by importance):
1. **Load transfer** — no longitudinal/lateral weight transfer, so per-axle grip
   doesn't change with what the car is doing. Biggest gap. Needs **CG height**,
   which is the one measurement nobody has taken.
2. **Tyre saturation** — the tyre model is linear (force ∝ slip angle) with no
   peak-and-fall-away, so there is no true limit-of-adhesion behaviour.
3. **Grip is configured, not estimated.** μ is a fixed parameter; nothing measures
   available grip online.
4. No tyre temperature/wear, no aero, no suspension.
5. Actuator *values* are FS estimates (the *structure* transfers to hardware).

See `TOR27_physics_realism.docx` and `MPC_TUNING.md` (the latter has a
fill-in-the-blank table of every VD parameter and how to measure it).

---

## 8. Open work, in priority order

1. **Map-relative localization.** With a pre-given map the car dead-reckons and
   leans on the EKF's landmark correction; it does not match observed cones to the
   known map each frame. This is the largest remaining sim-to-real gap.
2. **Obstacle detection wired to a real sensor path.** Either narrow the lidar
   corridor and reject returns matching a mapped cone, or publish obstacles from
   YOLO detections that match no known cone.
3. **Load transfer + a saturating tyre model** (see §7). Can be built now with
   estimated values, structured so measured numbers drop in.
4. **Nose-reject box and lidar should also come from TF.** The nose box is still
   tuned to the old camera position; move the camera forward and it masks real
   cones. Lidar `LaserScan` arrives in `lidar_link` but the obstacle corridor
   assumes base_link.
5. **End-to-end mission test.** Unit tests cover the maths; nothing exercises a
   whole mission automatically.
6. Perception degrades past 15 m (~−0.18 m range bias, ~1% scale) and 4–5 cones a
   lap are never mapped.

---

## 9. Reproduce the headline results

```bash
# baseline (should give DOO 8, off-course 1.25%, lap 55.38 s)
python3 tools/bench.py --mission trackdrive --seed 7 --runs 3

# perception (should give ~0.033 m, 100% precision)
#   run the sim + stack with use_cone_dataset:=false auto_race:=false first
python3 tools/perception_check.py --calibrate --duration 200

# prove sensor-mount independence: move the camera in
# src/fs_vehicle/urdf/fs_car.urdf.xacro, change NO perception parameter,
# rebuild fs_vehicle, and the perception numbers should not move.

# full test suite (run per-package: rootdirs differ)
for f in src/fsd_control/test/*.py src/fsd_planning/test/*.py src/simulator/test/*.py; do
  python3 -m pytest "$f" -q
done
python3 src/fsd_control/fsd_control/validate_actuator.py
```

---

## 10. Working notes for an agent

- **Distrust a dormant component's first output.** `track_monitor` had never run;
  turning it on gave DOO=1, which looked plausible and was wrong. Three bugs later
  the real answer was 8. Sanity-check any new measurement against an independent
  path before believing it.
- **Decompose errors along physically meaningful axes.** Splitting perception error
  into signed *range* and *bearing* immediately separated three bugs that were
  indistinguishable in the aggregate number.
- **A constant ratio is a geometric error; a scaling one is slip/noise.** That
  distinction found the differential bug.
- **Never A/B on a single run**, and check the node graph is clean first (§0.1).
- Long sim runs exceed the Bash timeout — run them in the background and poll the
  output file, or use an `until grep -q ... ; do sleep N; done` wait.
- Memory notes for this project live in
  `~/.claude/projects/-home-navalag123-Desktop-TOR27-dv/memory/`.
