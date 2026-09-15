# TOR27_dv — Complete Workspace Analysis

A descriptive analysis of the TOR27_dv autonomy workspace and how to run the
simulations. Companion to README / ARCHITECTURE / INTERFACE / SIM / MPC / RUNBOOK.

## What this workspace is

Three things in one ROS 2 Jazzy colcon workspace:

1. **The on-car autonomy stack** — perception, localization, planning, and control
   that run on the Jetson Orin Nano and drive the real car over CAN.
2. **A Gazebo Harmonic simulator** (vendored) — generates FS tracks and a
   sensor-equipped car so the whole loop runs off-car.
3. **An offline control-dev sandbox** — a pure-Python vehicle-dynamics + MPC
   environment for designing and tuning the controller without ROS.

## The tree (annotated)

```
TOR27_dv/
├── README.md         overview + folder breakdown
├── ARCHITECTURE.md   3-layer system design, grounded in FS 2026 rules
├── INTERFACE.md      software <-> embedded (CAN) topic contract
├── SIM.md            running the stack in the simulator
├── MPC.md            the vehicle-dynamics MPC + tuning
├── RUNBOOK.md        step-by-step Ubuntu 24.04 setup + run
├── OVERVIEW.md       this document
└── src/
    │  -- on-car autonomy --
    ├── my_custom_msgs/         Cone.msg, ConeArray.msg  (the cone data type)
    ├── my_detection_package/   PERCEPTION
    │     camera_node.py           RealSense driver -> /camera/color_image,depth,info
    │     cone_detection_node.py   YOLO + depth back-projection -> /cones   (on-car)
    │     yolo_node.py             YOLO + ground projection -> /cones       (mono / sim)
    │     slam_node.py             accumulate detections -> /map/cones
    │     display_node.py          debug bird's-eye viewer
    │     training/pascalvoc_to_yolo.py   multi-source dataset compiler
    ├── fsd_localization/       LOCALIZATION
    │     config/ekf.yaml, navsat.yaml    robot_localization dual-EKF config
    │     localization_monitor.py         health gate -> /as/localization_ok
    ├── fsd_planning/           PLANNING + AUTONOMOUS-SYSTEM
    │     core/  centerline.py, raceline.py, geometry.py, planner.py,
    │            autonomous_system.py       (pure-Python math, unit-tested)
    │     planning_node.py        explore->race, pure-pursuit, /cmd_vel, /planning/path
    │     test/                   AS-state-machine + planning-math tests
    ├── fsd_control/            CONTROL + CAN
    │     control_node.py         kinematic steering + speed PID -> /actuator/*
    │     mpc_control_node.py     the MPC path-tracker -> /actuator/*
    │     can_adapter.py          /actuator/* <-> CAN <-> /as/*, /vehicle/speed
    │     wheel_odometry.py       /vehicle/speed -> Odometry for the EKF
    │     actuator_to_twist.py    sim adapter: /actuator/* -> /cmd_vel
    │     core/  vehicle_dynamics.py, mpc.py, harness.py   (VD + MPC + auto-tuner)
    │     test/                   CAN-integrity + vehicle-dynamics + MPC tests
    ├── fsd_drivers/            SENSOR DRIVERS
    │     config/sbg_ellipse_n.yaml, launch/, udev/99-sbg.rules
    ├── fsd_bringup/            LAUNCH + VIZ/EVAL GLUE
    │     launch/deploy.launch.py        on-car bring-up (the whole car)
    │     launch/sim_autonomy.launch.py  the stack wired to the sim
    │     viz_node.py            cones + telemetry-HUD markers for RViz
    │     sim_signals.py         stands in for the VCU (arms the AS in sim)
    │     control_metrics.py     cross-track + lap-time logger (pid vs mpc)
    │     rviz/autonomy.rviz     RViz layout
    │  -- the Gazebo simulator (vendored) --
    ├── simulator/              track generator, Textual TUI, sim bringup launch
    ├── fs_vehicle/             sim car URDF/world, ROS<->GZ bridge configs, RViz
    └── fs_vehicle_plugins/     Gazebo Ackermann-drive plugin (C++)
```

## Package-by-package

**my_custom_msgs** — defines `Cone{x,y,z,classification}` (constants `UNKNOWN=0,
BLUE=1, YELLOW=2`) and `ConeArray`. Every stage speaks these.

**my_detection_package (perception)** — two detector paths sharing one output
(`/cones`, base_link frame): `cone_detection_node` (real car: YOLO boxes +
RealSense **depth** back-projected with the camera->base_link extrinsic +
median-depth sampling) and `yolo_node` (sim: YOLO on the **mono** ZED image +
flat-ground projection). `slam_node` transforms detections into the world frame
with the fused pose and accumulates them into `/map/cones` — class-gated
association, min-hits confirmation, bounded growth. `training/pascalvoc_to_yolo.py`
compiles annotation sources into a YOLO dataset (used to build the 210-image set).

**fsd_localization** — a `robot_localization` **dual EKF**: an odom-frame filter
(wheel speed + IMU -> smooth continuous pose) and a map-frame filter (+ GPS via
`navsat_transform` -> globally-anchored `/odometry/filtered`). `localization_monitor`
watches freshness + covariance and publishes `/as/localization_ok`, which gates
the AS from arming with a bad pose.

**fsd_planning** — the brain. `core/` is ROS-free, unit-tested math: `centerline.py`
(Delaunay-gate centerline extraction + greedy loop walk), `raceline.py`
(minimum-curvature **L-BFGS-B** optimization with corridor bounds,
fallback-to-centerline, re-resample), `geometry.py` (curvature, boundary
half-widths, **friction-ellipse speed profile**), `autonomous_system.py` (the FS
**T14.8 state machine**: Off->Ready->Driving->Finished/Emergency, 5 s ready-hold,
3 s driving-delay, EBS latch, fail-safe safety-check gating). `planning_node.py`
runs it at 20 Hz: explore while mapping -> build the raceline on lap close ->
track it with pure-pursuit, publishing `/cmd_vel`, `/as/state`, and
`/planning/path` (for RViz + the MPC).

**fsd_control** — turns the plan into `/actuator/{steering_angle,throttle,brake}`,
two interchangeable controllers: `control_node` (kinematic steering recovery +
speed PID + all the fail-safe braking) and `mpc_control_node` (the
vehicle-dynamics MPC tracking `/planning/path`). `core/` holds `vehicle_dynamics.py`
(kinematic + **dynamic bicycle** models, FS-estimate params), `mpc.py` (LTV-MPC as
a cvxpy QP with the friction-ellipse coupling), and `harness.py` (standalone
closed-loop sim + **auto-tuner**). `can_adapter.py` is the only node that knows CAN
(TX counter+checksum, RX validation + liveness watchdog, T11.9). `actuator_to_twist.py`
bridges `/actuator/*` -> `/cmd_vel` for the sim.

**fsd_drivers** — SBG Ellipse-N IMU launch/config (+ GPS remap, udev template).
Camera comes from `camera_node`; wheel speed from CAN.

**fsd_bringup** — the wiring. `deploy.launch.py` brings up the whole car (TF tree,
localization, perception, planning, control); `sim_autonomy.launch.py` wires the
stack to the sim. Plus `viz_node` (cone markers + floating telemetry HUD for RViz),
`sim_signals` (fakes the VCU's ASMS/Go/mission so the car arms in sim), and
`control_metrics` (logs cross-track + lap times to a tagged CSV for pid-vs-mpc
comparison).

**simulator / fs_vehicle / fs_vehicle_plugins** — the vendored Gazebo sim:
procedural FS track generator (trackdrive/skidpad/acceleration), the
sensor-equipped car (URDF, LiDAR/camera/IMU, ROS<->GZ bridge), and the custom
Ackermann-drive plugin. It exposes `/cmd_vel` (in), `/odometry/wheels`, `/imu/data`,
`/camera/image_raw`, `/scan`, `/tf` (out).

## End-to-end data flow

```
camera --/camera/*--> perception --/cones--> planning --/cmd_vel--> control --> CAN --> VCU
IMU/GPS-> localization(EKF)       /map/cones (raceline+AS)         (PID | MPC)       |
CAN speed-> /odometry/filtered ------------------+                  /actuator/*------+
```

The **software<->embedded boundary** is just `/actuator/*` (out) and `/as/*` +
`/vehicle/speed` (in) — `can_adapter` owns CAN. The **safety layer (EBS/SDC/RES) is
hardwired**, independent of the Jetson.

# How to run the simulations

Two "simulations": the **Gazebo** end-to-end sim, and the **offline MPC harness**.

## Prereqs (Ubuntu 24.04, once — full detail in RUNBOOK.md)

```bash
sudo apt install -y ros-jazzy-ros-gz ros-jazzy-ros-gz-bridge ros-jazzy-robot-localization \
  ros-jazzy-rviz2 ros-jazzy-xacro ros-jazzy-robot-state-publisher python3-opencv
pip install --break-system-packages ultralytics "numpy<2"   # keep numpy<2 (ROS Jazzy is NumPy 1.x); cvxpy (MPC) goes in its own venv — see MPC.md
cd ~/TOR27_dv
rosdep install --from-paths src --ignore-src -r -y --skip-keys "sbg_driver"
colcon build --symlink-install
source install/setup.zsh   # zsh; source in every terminal (setup.bash silently no-ops in zsh)
```

## A. Gazebo end-to-end sim (two terminals)

```bash
# Terminal 1 -- the simulator (Gazebo + car + sensors)
ros2 launch simulator sim.launch.py track_type:=trackdrive gz_headless:=true render_mode:=high   # or skidpad | acceleration
#   render_mode:=high is REQUIRED — the model detects nothing on the default cylinder cones

# Terminal 2 -- the autonomy stack + RViz (HUD, cones, planned line, camera)
ros2 launch fsd_bringup sim_autonomy.launch.py mission:=trackdrive model_path:=/abs/best.pt
```

Variations (Terminal 2), building up:

| Goal | Command additions |
|---|---|
| Verify integration without a model | `run_perception:=false` (no cones -> no driving, but confirms wiring) |
| Phase B — planner drives sim directly | (default) — `/cmd_vel` straight to sim |
| Phase C — kinematic PID controller in loop | `control:=true controller:=pid` |
| Phase C — vehicle-dynamics MPC in loop | `control:=true controller:=mpc mpc_q_pos:=3.0 mpc_rd_steer:=8.0` |
| Quantitative eval (writes CSV) | add `metrics:=true` -> `control_metrics_<controller>.csv` |
| No RViz | `launch_rviz:=false` |

The car **arms itself** (`sim_signals` fakes the VCU: mission + ASMS, then "Go"
after `go_delay` s) and drives. In RViz you see the **cone map**, the **planned
raceline** (green), the **camera feed**, and a **telemetry HUD** (AS state / speed /
target). To compare controllers, run once with `controller:=pid metrics:=true` and
once with `controller:=mpc metrics:=true`, Ctrl-C each for its summary, and diff the
two CSVs.

> One dependency: the sim loop needs a `best.pt` (YOLO). Train the sim model with
> `ros2 launch simulator autolabel.launch.py` -> `yolo detect train ...`, or bring
> one in. Without it, use `run_perception:=false`.

## B. Offline MPC "simulation" (no ROS/Gazebo)

```bash
python3 -m fsd_control.core.harness        # auto-tunes MPC weights, runs a lap, saves mpc_harness.png
python3 -m fsd_control.core.harness run    # run current weights only
colcon test --packages-select fsd_planning fsd_control   # unit tests
```

This runs the MPC against the **dynamic bicycle plant** on a test oval and reports
cross-track / steering-smoothness / feasibility — the fast loop for tuning before
Gazebo.

## Current status

- **Done in code:** perception (both paths), localization + health monitor,
  planning + AS state machine, control (PID and MPC + friction-ellipse coupling),
  CAN scaffolding (T11.9), sim integration, RViz+HUD, metrics, the compiled
  210-image cone dataset, unit tests.
- **Needs on-car values (all parameterized / TODO'd):** CAN `.dbc` ids/scaling,
  measured TF/camera extrinsics, EKF covariances + declination, `steer_sign`,
  measured VD params, and a trained `best.pt`.
- **Not yet run on hardware or Linux** — first real signals are `colcon build`,
  `colcon test`, and the sim bring-up.

Docs: README (overview) · ARCHITECTURE (rules/safety) · INTERFACE (CAN contract) ·
SIM (sim details) · MPC (controller) · RUNBOOK (setup steps).
