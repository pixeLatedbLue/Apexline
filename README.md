# TOR27_dv

The autonomy workspace for the driverless car (ROS 2 Jazzy). It contains three
things in one colcon workspace:

1. **The on-car autonomy stack** — perception, localization, planning, and
   control that run on the Jetson and drive the real car over CAN.
2. **A Gazebo simulator** (vendored) — generates FS tracks and a sensor-equipped
   car, so the whole perception → planning → control loop can be exercised
   off-car.
3. **An offline control-development environment** — a pure-Python vehicle-dynamics
   + MPC sandbox for designing and tuning the controller without ROS/Gazebo.

> Nothing here has run on the real car yet. The logic is written and checked
> offline; every part that touches hardware (CAN ids, sensor mounts, EKF tuning,
> steering sign, measured vehicle-dynamics params) is marked in the code and
> listed under [What you must fill in](#what-you-must-fill-in-before-driving).

---

## Repository layout

```
TOR27_dv/
├── README.md          ← this file
├── ARCHITECTURE.md    ← 3-layer system design, grounded in the FS 2026 rules
├── INTERFACE.md       ← the software ↔ embedded (CAN) topic contract
├── SIM.md             ← running the stack in the Gazebo simulator
├── MPC.md             ← the vehicle-dynamics MPC controller + tuning
└── src/
    │   ── on-car autonomy stack ───────────────────────────────────────────
    ├── my_custom_msgs/          Cone + ConeArray message definitions
    ├── my_detection_package/    perception: camera → cones
    │     camera_node.py           Intel RealSense driver (color+depth+info)
    │     cone_detection_node.py   YOLO + depth back-projection → /cones   (on-car)
    │     yolo_node.py             YOLO + ground projection → /cones        (mono / sim)
    │     slam_node.py             accumulate detections → /map/cones
    ├── fsd_localization/        robot_localization dual-EKF (IMU+GPS+wheel)
    │     localization_monitor.py  publishes /as/localization_ok (health gate)
    │     config/                  ekf.yaml, navsat.yaml
    ├── fsd_planning/            planner + Autonomous-System state machine
    │     core/                    the math: centerline, raceline, geometry,
    │                              autonomous_system (no ROS, unit-tested)
    │     planning_node.py         explore→race, pure-pursuit, /cmd_vel, /planning/path
    ├── fsd_control/             control + the CAN bridge
    │     control_node.py          kinematic steering + speed PID → /actuator/*
    │     mpc_control_node.py      the MPC path tracker → /actuator/*
    │     can_adapter.py           /actuator/* ↔ CAN ↔ /as/*, /vehicle/speed
    │     wheel_odometry.py        /vehicle/speed → Odometry for the EKF
    │     actuator_to_twist.py     sim adapter: /actuator/* → /cmd_vel
    │     core/                    vehicle_dynamics, mpc, harness (VD/MPC dev code)
    ├── fsd_drivers/             sensor drivers (SBG Ellipse-N IMU; udev template)
    ├── fsd_bringup/             launch files + visualisation / eval glue
    │     launch/deploy.launch.py        on-car bring-up (the whole car)
    │     launch/sim_autonomy.launch.py  the stack wired to the simulator
    │     fsd_bringup/viz_node.py        cones + telemetry-HUD markers for RViz
    │     fsd_bringup/sim_signals.py     stands in for the VCU (arms the AS in sim)
    │     fsd_bringup/control_metrics.py cross-track + lap-time logger (pid vs mpc)
    │     rviz/autonomy.rviz             the RViz layout
    │   ── the Gazebo simulator (vendored) ──────────────────────────────────
    ├── simulator/               FS track generator, bringup launch, Textual TUI
    ├── fs_vehicle/              sim car URDF/world, ROS↔GZ bridge configs, RViz
    └── fs_vehicle_plugins/      Gazebo Ackermann-drive plugin (C++)
```

---

## How it works

Data flows in one direction through the stack; each stage is a ROS package.

```
  sensors / drivers              autonomy                         actuation
  ----------------               --------                         ---------
  camera ─/camera/*─► perception ─/cones──► planning ─/cmd_vel─► control ─► CAN ─► VCU
  IMU   ─/imu/data─┐  (YOLO +      /map/cones (raceline +        (PID or MPC)        │
  GPS   ─/gps/fix─►  localization  ◄──┐      AS state machine)        ▲              ▼
  CAN   ─/vehicle/speed─►(dual EKF)   │                               │     /actuator/{steer,throttle,brake}
                         └─/odometry/filtered────────────────────────┘
```

- **Perception** (`my_detection_package`): YOLO detects cones in the camera image;
  on-car it back-projects with the RealSense depth, in sim it ground-projects a
  mono image. `slam_node` accumulates them into a stable `/map/cones`.
- **Localization** (`fsd_localization`): a `robot_localization` dual-EKF fuses
  wheel speed + IMU (continuous `odom` pose) and GPS (globally-anchored `map`
  pose) into `/odometry/filtered`. `localization_monitor` gates AS arming on it.
- **Planning** (`fsd_planning`): explores while mapping, then builds a
  **minimum-curvature raceline** with a **friction-ellipse speed profile** and
  tracks it. The **AS state machine** (Off→Ready→Driving→Finished/Emergency,
  FS T14.8) decides when the car may move. Outputs `/cmd_vel` + `/planning/path`.
- **Control** (`fsd_control`): turns the plan into `/actuator/{steering_angle,
  throttle, brake}` — either the kinematic **PID controller** or the
  vehicle-dynamics **MPC**. `can_adapter` is the only node that knows the car's
  CAN database and bridges those topics to the VCU.

The safety layer (EBS / shutdown circuit / RES) is **hardwired and independent of
the Jetson** — see [ARCHITECTURE.md](ARCHITECTURE.md). The software ↔ embedded
boundary is just the `/actuator/*` and `/as/*` topics — see [INTERFACE.md](INTERFACE.md).

---

## Build

ROS 2 Jazzy. The on-car stack needs:

```bash
sudo apt install -y ros-jazzy-robot-localization ros-jazzy-ros2-socketcan ros-jazzy-can-msgs
pip install --break-system-packages ultralytics "numpy<2" scipy opencv-python
# IMPORTANT: keep numpy<2 — ROS Jazzy (cv_bridge) and the apt scipy/matplotlib are
# built for NumPy 1.x; a NumPy-2 stack makes them ImportError. (cvxpy for the MPC
# harness wants NumPy>=2, so run that in its own venv — see MPC.md.)
# SBG Ellipse-N driver: build sbg_ros2 ('sbg_driver') from source into src/
#   https://github.com/SBG-Systems/sbg_ros2
cd TOR27_dv && colcon build --symlink-install
source install/setup.zsh   # zsh: use setup.zsh, NOT setup.bash (sourcing .bash from zsh silently does nothing)
```

Extra dependencies per context:
- **Simulator**: Gazebo Harmonic (gz-sim 8), `ros-jazzy-ros-gz-bridge`,
  `python3-textual`. See [SIM.md](SIM.md).
- **MPC controller**: `pip install cvxpy osqp matplotlib`. See [MPC.md](MPC.md).

`my_custom_msgs` builds first (colcon handles the ordering).

---

## Running it — three contexts

### 1. On the car

Bring up the CAN bridge (vehicle-specific), then the stack:

```bash
sudo ip link set can0 up type can bitrate 500000
ros2 run ros2_socketcan socket_can_sender_node   --ros-args -p interface:=can0
ros2 run ros2_socketcan socket_can_receiver_node --ros-args -p interface:=can0

ros2 launch fsd_bringup deploy.launch.py mission:=trackdrive model_path:=/abs/best.pt sensors:=true
```

The car stays still until ASMS, mission, and Go arrive from the VCU over CAN;
`/as/emergency` latches a stop. Watch `ros2 topic echo /as/state`.

### 2. In the simulator  (see [SIM.md](SIM.md))

```bash
# terminal 1: Gazebo  (render_mode:=high is REQUIRED — the model detects nothing on the default cylinder cones)
ros2 launch simulator sim.launch.py track_type:=trackdrive gz_headless:=true render_mode:=high
# terminal 2: the stack + RViz
ros2 launch fsd_bringup sim_autonomy.launch.py mission:=trackdrive \
  model_path:=$PWD/install/my_detection_package/share/my_detection_package/best.pt
# terminal 3 (optional): the keyboard control panel — see CONTROLS.md
ros2 run fsd_bringup control_panel
```

This opens **RViz with a live cone map, the planned raceline, the camera feed,
and a telemetry HUD** (no terminal panel needed). Add `control:=true
controller:=mpc` to put the MPC in the loop, and `metrics:=true` to log
cross-track + lap times. Runtime controls (STOP/END/obstacle/mission/…) and the
keyboard panel are in **[CONTROLS.md](CONTROLS.md)**; `mission:=skidpad` (with
`track_type:=skidpad`) drives the figure-8.

### 3. Offline control development  (see [MPC.md](MPC.md))

```bash
python -m fsd_control.core.harness   # auto-tunes the MPC weights, plots a lap
colcon test --packages-select fsd_planning fsd_control   # unit tests
```

---

## The control stack

Two interchangeable controllers, same `/actuator/*` output:

- **`control_node`** — kinematic: recovers the road-wheel angle from `/cmd_vel`
  (`atan2(L·yaw_rate, speed)`) + a speed PID split into throttle/brake. Robust,
  the default. Brakes on emergency, on a `/cmd_vel` timeout, on odom staleness,
  and at standstill.
- **`mpc_control_node`** — vehicle-dynamics MPC: tracks `/planning/path` over a
  ~1 s horizon, respecting steering/rate/accel and friction-ellipse limits, on a
  bicycle model. Developed/tuned in the pure-Python harness
  (`fsd_control/core/{vehicle_dynamics,mpc,harness}.py`), then run as a node.
  See [MPC.md](MPC.md).

Compare them quantitatively in sim with `control_metrics` (`metrics:=true`): it
logs cross-track error + per-lap times to `control_metrics_<controller>.csv`.

---

## What you must fill in before driving

1. **CAN database** — ids, byte layout, scaling, and the checksum/counter
   algorithm in `fsd_control/can_adapter.py` are placeholders; set them from your
   VCU `.dbc` (the T11.9 integrity scaffolding — rolling counter, checksum,
   liveness watchdog — is implemented, but the algorithm/positions are guesses).
2. **Sensors** — IMU done (set the SBG serial port in
   `fsd_drivers/config/sbg_ellipse_n.yaml`; udev template in `fsd_drivers/udev/`).
   Camera done (RealSense `camera_node`). GPS: SBG `/imu/nav_sat_fix` is remapped
   to `/gps/fix`; enable `log_gps1_pos/vel` once the GNSS antenna is fitted.
3. **Camera mount + TF tree** — set `camera_x_offset/z_offset/pitch` and the
   placeholder static transforms (`base_link→imu_link/camera_link/gps`) in
   `deploy.launch.py` to the measured mounting on the assembled car.
4. **EKF tuning** — covariances, frames, and `magnetic_declination_radians` in
   `fsd_localization/config`; confirm the IMU heading/ENU convention.
5. **Steering sign + ratio** — bench-check `steer_sign` (+1/−1) and apply the
   steering ratio in `can_adapter` (a flipped sign drives the car off course).
6. **Vehicle-dynamics params** — mass, CG, inertia, tyre cornering stiffness in
   `fsd_control/core/vehicle_dynamics.py` are FS estimates; replace with measured
   values for the MPC.
7. **Perception model** — a `best.pt` trained on cones the camera will see (drop
   it in `my_detection_package/my_detection_package/` or pass `model_path:=`).
8. **Safety checks** — `planning_node` runs `require_safety_checks:=true`, so the
   AS arms only once `/as/asb_ok`, `/as/ts_active`, `/as/brakes_engaged`, and
   `/as/localization_ok` are all true.

---

## Safety

- Both controllers command full brake on emergency, on a command timeout, and at
  standstill. **Keep a hardware emergency stop independent of this software.**
- The EBS / shutdown circuit is hardwired and must work with the Jetson off.
- Bench-test the CAN scaling with the wheels off the ground before any track run.

---

## Status

| Part | State |
|---|---|
| Perception (camera → cones) | code done (depth back-projection + extrinsic, mono sim path); needs `best.pt` + measured camera mount |
| Planning + AS state machine | done; min-curvature raceline w/ bounds + fallback + friction-ellipse speed; AS gated on real safety checks |
| Localization (dual EKF + monitor) | done; needs on-car tuning |
| Control — PID | done; e-stop, odom-staleness + cmd timeout braking, steering slew + `steer_sign` |
| Control — MPC | built (model + MPC + harness/auto-tune + ROS node); validate/tune on Linux (cvxpy needs a numpy≥2 venv — see MPC.md) |
| CAN adapter | structure + T11.9 scaffolding done; ids/scaling/checksum from `.dbc` |
| TF tree | placeholder static transforms wired; measure on the car |
| Simulator | vendored + integrated (`sim_autonomy.launch.py`, RViz+HUD, pid/mpc, metrics); run `render_mode:=high` |
| Runtime controls | STOP/END/CONTINUE/RACE/RESET/PAUSE, obstacle (manual/lidar/both), **skidpad figure-8**, mission select, keyboard panel — see [CONTROLS.md](CONTROLS.md) |
| Drivers | SBG IMU done; camera done; GPS via SBG GNSS once antenna fitted |
| Tests | unit tests: AS state machine, planning math, CAN integrity, vehicle dynamics, MPC |

See [OVERVIEW.md](OVERVIEW.md) (full workspace analysis, also as OVERVIEW.pdf) ·
[ARCHITECTURE.md](ARCHITECTURE.md) · [INTERFACE.md](INTERFACE.md) ·
[SIM.md](SIM.md) · [CONTROLS.md](CONTROLS.md) · [MPC.md](MPC.md) ·
[RUNBOOK.md](RUNBOOK.md) · [CHANGELOG.md](CHANGELOG.md).
