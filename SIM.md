# Running TOR27_dv in the Gazebo simulator

The simulator (ROS 2 Jazzy + Gazebo Harmonic) now lives in this workspace, so the
on-car autonomy stack and the sim build together and you can validate
perception → planning → control offline before the car.

## Packages added

| Package | What it is |
|---|---|
| `simulator` | track generator, bringup launch, Textual TUI |
| `fs_vehicle` | car URDF/xacro, world SDF, ROS↔GZ bridge configs, RViz |
| `fs_vehicle_plugins` | Gazebo Ackermann-drive plugin (C++) |

These are unchanged from upstream except packaging cleanup. They need **Ubuntu
24.04 + ROS 2 Jazzy + Gazebo Harmonic + `python3-textual`** — they do **not** run
on Windows. Build the whole workspace on Linux:

```bash
cd TOR27_dv
rosdep install --from-paths src --ignore-src -r -y --skip-keys "sbg_driver"
pip install --break-system-packages ultralytics "numpy<2"   # keep numpy<2 (ROS Jazzy is NumPy 1.x)
colcon build --symlink-install
source install/setup.zsh   # zsh; sourcing setup.bash from a zsh shell silently registers nothing
```

## Run (two terminals)

```bash
# 1) the simulator (Gazebo + car + sensors). render_mode:=high is REQUIRED —
#    the model detects nothing on the default 'performance' (cylinder) cones.
ros2 launch simulator sim.launch.py track_type:=trackdrive gz_headless:=true render_mode:=high

# 2) the autonomy stack, wired to the sim
ros2 launch fsd_bringup sim_autonomy.launch.py mission:=trackdrive \
  model_path:=$PWD/install/my_detection_package/share/my_detection_package/best.pt

# 3) (optional) the keyboard control panel — STOP/END/obstacle/mission/… (see CONTROLS.md)
ros2 run fsd_bringup control_panel
```

The car arms itself (`sim_signals` stands in for the VCU: it asserts mission +
ASMS, then "Go" after `go_delay` seconds) and drives.

Useful args on `sim_autonomy.launch.py`: `mission:=` (trackdrive|skidpad|autocross|
acceleration), `model_path:=/abs/best.pt`, `run_perception:=false` (skip perception),
`obstacle_mode:=manual|lidar|both|off`, `auto_race:=true|false`, `max_speed:=`,
`go_delay:=`, `launch_rviz:=false`. **Runtime controls (STOP/END/CONTINUE/obstacle/
mission select) and the keyboard panel are documented in [CONTROLS.md](CONTROLS.md).**

## Visualisation (RViz + HUD)

`sim_autonomy.launch.py` opens **RViz** with the `autonomy.rviz` layout by
default, fed by `viz_node`. No terminal TUI needed — launch from the command line
and watch it in RViz. You get:

- **Cones** — the accumulated map (`/map/cones`) and live detections (`/cones`)
  as colour-coded cylinders (`/viz/cones`).
- **Planned path** — the line the planner is driving: the local path while
  mapping, the min-curvature raceline while racing (`/planning/path`, green).
- **Telemetry HUD** — a panel floating above the car (`/viz/hud`) showing AS
  state, measured speed, and target speed.
- **Car model**, **camera feed** (`/camera/image_raw`), **TF**, and **LiDAR**
  (off by default — tick it on in RViz).

`viz_node` works on the real car too (point `odom_topic` at `/odometry/filtered`).

## How the sim maps to the stack

| Concern | Sim provides | How the stack consumes it |
|---|---|---|
| Pose | full Gazebo odometry on **`/odometry/wheels`** (pose+twist) + `/tf` | stack `odom_topic` is pointed at `/odometry/wheels`; **the EKF is skipped** (sim has no GPS) |
| Cones | monocular **`/camera/image_raw`** + `/camera/camera_info` | legacy ground-projection **`yolo_node`** → `/cones`, then `slam_node` → `/map/cones` |
| Drive | subscribes **`/cmd_vel`** (Twist) | the planner publishes `/cmd_vel` **directly** — `control_node` + `can_adapter` are not used in sim |
| Clock | `/clock` | every stack node runs with **`use_sim_time:=true`** |
| IMU | `/imu/data` | unused in this wiring (pose comes from sim odom) |

### Important: do NOT run the on-car odometry/control in sim
- The sim already publishes `/odometry/wheels`. **Don't** launch
  `fsd_control/wheel_odometry` — it publishes the same topic and would collide.
- `control_node`/`can_adapter` are the *real-car* actuation. In sim the planner's
  `/cmd_vel` drives the car directly, so they're omitted.

## Dependency: the perception model
`yolo_node` needs a `best.pt` trained on **sim** cone images (one is already bundled
in `my_detection_package/share/`). Its class map + thresholds live in
`sim_perception.launch.py`: **`blue_class=0, yellow_class=4`** (the model is 5-class:
blue / large-orange / orange / unknown / yellow), **`conf=0.08`** (it detects these
sim cones weakly), and **`min_range=2.0`** (drops phantom detections that project
onto the car and would wreck the centreline). `run_perception:=false` brings up
planning alone (idles without cones — useful for checking the AS/`/cmd_vel`
plumbing). Retrain with the sim's auto-labeler if you swap the model.

## Phase C — control_node in the loop

Add `control:=true` to put a real controller between the planner and the sim, and
`controller:=pid|mpc` to choose which:

```bash
# kinematic PID/steering controller (control_node)
ros2 launch fsd_bringup sim_autonomy.launch.py mission:=trackdrive control:=true controller:=pid
# vehicle-dynamics MPC (mpc_control_node) - see MPC.md
ros2 launch fsd_bringup sim_autonomy.launch.py mission:=trackdrive control:=true controller:=mpc
```

Flow:
```
# pid:  planning → /planning/cmd_vel → control_node     → /actuator/* → actuator_to_twist → /cmd_vel → sim
# mpc:  planning → /planning/path    → mpc_control_node → /actuator/* → actuator_to_twist → /cmd_vel → sim
```
The MPC tracks the planner's `/planning/path` directly (it computes its own
friction-limited speed cap), so it ignores `/planning/cmd_vel`. Its VD params and
the harness-tuned weights are ROS params on `mpc_control_node`.

`actuator_to_twist` ([fsd_control](src/fsd_control/fsd_control/actuator_to_twist.py))
bridges the interface mismatch: `control_node` emits the *real-car* commands
(steering angle + normalized throttle/brake), while the sim's Ackermann plugin
wants a Twist. The adapter integrates throttle/brake into a speed command (clamped
near the measured speed) and turns the steering angle into the matching yaw rate.
It is **sim-only** — on the car those `/actuator/*` go to the VCU via `can_adapter`.

This is the testbed for the VD-aware controller: swap `control_node`'s steering
law (currently the kinematic `atan2(L·ω/v)`) for a dynamics-aware one and watch
the result in the same RViz view.
