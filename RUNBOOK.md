# Runbook — Ubuntu 24.04

Step-by-step to build and run TOR27_dv (on-car stack + simulator + MPC) on
Ubuntu 24.04 with ROS 2 Jazzy + Gazebo Harmonic.

> Tip: do the steps in order. Steps 1–3 work immediately and need no perception
> model; the full driving loop (step 5) needs a trained `best.pt`.

---

## 0. Install dependencies (one time)

**ROS 2 Jazzy** — if not already installed, follow
https://docs.ros.org/en/jazzy/Installation/Ubuntu-Install-Debs.html, then:
```bash
sudo apt install -y ros-jazzy-desktop python3-colcon-common-extensions python3-rosdep
sudo rosdep init 2>/dev/null; rosdep update
echo 'source /opt/ros/jazzy/setup.bash' >> ~/.bashrc && source ~/.bashrc
```

**Simulator + stack ROS deps** (Gazebo Harmonic, EKF, bridge, RViz):
```bash
sudo apt install -y \
  ros-jazzy-ros-gz ros-jazzy-ros-gz-bridge \
  ros-jazzy-robot-localization ros-jazzy-can-msgs ros-jazzy-ros2-socketcan \
  ros-jazzy-rviz2 ros-jazzy-xacro ros-jazzy-robot-state-publisher \
  python3-opencv python3-numpy python3-scipy
```

**Python packages** (Ubuntu 24.04 blocks system pip — `--break-system-packages`
installs into the python ROS uses; a venv with `--system-site-packages` also works):
```bash
# perception (needed to run YOLO; pulls torch, large). KEEP numpy<2 — ROS Jazzy's
# cv_bridge and the apt scipy/matplotlib are built for NumPy 1.x; a NumPy-2 stack
# makes them ImportError (you'll see "numpy.core.multiarray failed to import").
pip install --break-system-packages ultralytics "numpy<2"
# MPC harness ONLY: cvxpy wants numpy>=2, which conflicts with the ROS stack, so
# install it in its OWN venv, not system-wide:
#   python3 -m venv ~/mpcenv --system-site-packages && ~/mpcenv/bin/pip install cvxpy osqp matplotlib
```

---

## 1. Build the workspace

```bash
cd ~/TOR27_dv          # wherever you put it
# resolve ROS deps. skip sbg_driver (real IMU; not needed for sim)
rosdep install --from-paths src --ignore-src -r -y --skip-keys "sbg_driver"
colcon build --symlink-install
source install/setup.zsh   # zsh; sourcing setup.bash from a zsh shell silently registers nothing
```
If `fs_vehicle_plugins` (C++) fails on missing gz headers, install the matching
dev package: `sudo apt install ros-jazzy-ros-gz-sim` and rebuild.

**Source `install/setup.zsh` in every new terminal** (after sourcing
`/opt/ros/jazzy/setup.zsh`). In a bash shell use the `.bash` variants instead.

---

## 2. Unit tests (fast confidence check, no sim)

```bash
colcon test --packages-select fsd_planning fsd_control my_custom_msgs
colcon test-result --verbose
```
Expect the AS state-machine, planning-math, CAN-integrity, and vehicle-dynamics
tests to pass. The MPC tests skip automatically if cvxpy isn't installed.

---

## 3. Tune the MPC offline (no ROS/Gazebo)

```bash
python3 -m fsd_control.core.harness        # auto-tunes weights, saves mpc_harness.png
```
Reads out a ranked weight sweep + the best `q_pos`/`rd_steer`, and writes a plot
(track + speed + cross-track). Note the recommended weights — you'll pass them to
the MPC node in step 6. Good run = `rms_lat` ≲ 0.2–0.3 m, low `reversals/s`,
`infeasible 0%`.

---

## 4. Bring up the simulator + stack

**Terminal A — Gazebo:**
```bash
source install/setup.zsh   # zsh; sourcing setup.bash from a zsh shell silently registers nothing
ros2 launch simulator sim.launch.py track_type:=trackdrive gz_headless:=true render_mode:=high
# render_mode:=high is REQUIRED — best.pt detects nothing on the default
# 'performance' (colored-cylinder) cones. gz_headless:=true renders the camera fine
# and is robust on hybrid-graphics laptops; drop it to get the 3D Gazebo window.
```
Wait for Gazebo to load the track and spawn the car.

**Terminal B — the autonomy stack + RViz:** (no perception model yet → bring up
the plumbing only)
```bash
source install/setup.zsh   # zsh; sourcing setup.bash from a zsh shell silently registers nothing
ros2 launch fsd_bringup sim_autonomy.launch.py mission:=trackdrive run_perception:=false
```
RViz opens with the car, camera feed, TF, and the telemetry HUD. Without
perception there are no cones yet, so the car won't drive — this just confirms
the integration is healthy. Sanity checks (Terminal C):
```bash
source install/setup.zsh   # zsh; sourcing setup.bash from a zsh shell silently registers nothing
ros2 topic echo /as/state          # should reach "AS Driving"
ros2 topic list | grep -E "cones|cmd_vel|odometry"
```

---

## 5. Train the perception model (to close the loop)

`yolo_node` needs a `best.pt` trained on sim cone images.
```bash
# generate a labelled dataset from the sim's known cone positions
ros2 launch simulator autolabel.launch.py
# then train (ultralytics) on that dataset — produces best.pt
yolo detect train data=/path/to/dataset.yaml model=yolov8n.pt epochs=100 imgsz=640
```
Drop the resulting `best.pt` somewhere and note its absolute path.

---

## 6. Full loop — drive, and compare PID vs MPC

With Gazebo running (Terminal A), in Terminal B:

```bash
# perception + planning, planner drives the sim directly (phase B)
ros2 launch fsd_bringup sim_autonomy.launch.py mission:=trackdrive model_path:=/abs/best.pt

# PHASE C — kinematic PID controller in the loop, log metrics
ros2 launch fsd_bringup sim_autonomy.launch.py mission:=trackdrive \
  model_path:=/abs/best.pt control:=true controller:=pid metrics:=true

# PHASE C — the MPC (pass your tuned weights from the harness), log metrics
ros2 launch fsd_bringup sim_autonomy.launch.py mission:=trackdrive \
  model_path:=/abs/best.pt control:=true controller:=mpc metrics:=true \
  mpc_q_pos:=3.0 mpc_rd_steer:=8.0
```
`metrics:=true` writes `control_metrics_pid.csv` / `control_metrics_mpc.csv` and
prints per-lap time + cross-track. Stop a run with Ctrl-C in Terminal B to get the
summary; compare the two CSVs / summaries.

The MPC weights from step 3 are launch args: `mpc_q_pos:=`, `mpc_rd_steer:=`,
`mpc_rate:=` (lower the rate if the solver can't keep up). Other VD params /
weights are defaults in `mpc_control_node.py`.

---

## Troubleshooting

| Symptom | Fix |
|---|---|
| `pip install` → "externally managed environment" | add `--break-system-packages` (shown above) |
| `rosdep install` fails on `sbg_driver` | add `--skip-keys "sbg_driver"` (not needed for sim) |
| Gazebo black screen / very slow | `gz_headless:=true` (the camera still renders), or update GPU drivers. NB `render_mode:=performance` is faster but its cylinder cones break perception — use `high` |
| RViz "frame [odom] does not exist" | wait for Gazebo to spawn the car (TF appears a few seconds in) |
| No `/cones` published | model missing/not detecting — check `ros2 topic hz /cones`, verify `model_path:=`, retrain |
| Car never moves | `ros2 topic echo /as/state` — must be "AS Driving"; `sim_signals` asserts ASMS+Go after `go_delay` s |
| `mpc_control` exits: "cvxpy not installed" | `pip install --break-system-packages cvxpy osqp` |
| MPC laggy / can't keep up | lower its rate: `mpc_rate:=15.0` (real-time path is in MPC.md) |
| Nothing on a topic / "package not found" | did you `source install/setup.zsh` (zsh — **not** `.bash`) in that terminal? |
| Cones detected but the car drives randomly / cones sit on the car | phantom near-field detections; `yolo_node`'s `min_range` (2.0 m) rejects them — raise it or `conf:=` if still noisy |
| Car stops dead with "Low plan confidence" | it now CRAWLS through instead of dead-stopping; if still stuck, lower `min_confidence:=` or check perception coverage |
| `numpy.core.multiarray failed to import` | a NumPy-2 stack shadows the ROS one — `pip install --break-system-packages "numpy<2"` (step 0) |
| Full runtime controls / keyboard panel | see [CONTROLS.md](CONTROLS.md) — `ros2 run fsd_bringup control_panel` |
