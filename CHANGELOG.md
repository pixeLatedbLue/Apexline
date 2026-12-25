# Changelog

## 2026-12-26 — raceline optimiser now converges

- **Bug:** `minimum_curvature_raceline` gave SciPy no gradient, so L-BFGS-B
  estimated one by finite differences and hit its default 15000-evaluation limit
  before converging. The safety net then returned the **centreline**. This happened
  on both generated tracks (seeds 3 and 7) at every resolution tried, including the
  planner's default 240 points.
- **Fix:** supply the exact gradient and raise `maxiter` to 5000. It now converges on
  both tracks in about 0.1 s. Checked with SciPy 1.11.4 and 1.18.1.
- **Effect:** planning from mapped cones at 240 points, the computed lap time drops
  from 28.5 s to 27.5 s (seed 7) and from 27.5 s to 26.9 s (seed 3).
- **Not re-run in Gazebo.** The line now passes closer to the cones, so closed-loop
  figures recorded before this change (DOO, off-course and lap times in
  [HANDOFF.md](HANDOFF.md)) should be measured again.
- Added a regression test. The old corridor test only checked that the
  `fallback_to_centerline` key existed, not that it was false.

## 2026-07-03 — sim bring-up, ported control features, skidpad, and fixes

Everything below was validated live in the Gazebo simulator (trackdrive + skidpad,
`render_mode:=high`, headless). See [CONTROLS.md](CONTROLS.md) for the full control
reference and [RUNBOOK.md](RUNBOOK.md) / [SIM.md](SIM.md) for how to run.

### Getting the workspace to actually run (environment + config)
- **Sourcing (zsh):** source `install/setup.zsh`, **not** `setup.bash`. Sourcing the
  bash setup from a zsh shell silently registers nothing (`ros2` then reports
  "package not found"). The README/RUNBOOK now say this.
- **NumPy:** pinned **`numpy<2`** — ROS Jazzy's `cv_bridge`, and the apt `scipy`/
  `matplotlib`, are built for NumPy 1.x; a NumPy-2 user-site stack makes them
  `ImportError`. Removed the user-site NumPy-2 `scipy` so the system one is used.
  Consequence: the MPC harness's **`cvxpy` needs NumPy ≥ 2**, so run that in its own
  venv (see [MPC.md](MPC.md)).
- **Gazebo:** run **`gz_headless:=true render_mode:=high`**. `render_mode:=high`
  (realistic cone meshes) is **required** — the perception model detects nothing on
  the default `performance` (colored-cylinder) cones. Keep sim speeds gentle:
  aggressive driving (e.g. 8 m/s on a 9 m skidpad circle) crashes Gazebo's DART/ODE
  physics (`libode dDebug` abort).

### Perception fixes (`my_detection_package`)
- **Class mapping bug:** `best.pt` classes are `{0:blue, 1:large_orange, 2:orange,
  3:unknown, 4:yellow}`, but `yolo_node` defaulted `yellow_class=1` (large-orange),
  so real **yellow cones (class 4) were labelled UNKNOWN** and the planner got no
  right-hand boundary. Fixed in `sim_perception.launch.py`: `blue_class=0,
  yellow_class=4`.
- **Detection threshold:** lowered `conf` 0.4 → **0.08** (the model detects this
  sim's cones weakly); `model_path` must be an **absolute** path.
- **Phantom cones on the car (fixed after live report):** at `conf=0.08` YOLO also
  fires on the car's nose / near-field noise, and the ground-projection drops those
  false detections *onto the car* (r < 2 m), wrecking the local centreline → random
  steering. Added **`min_range` (2.0 m)** to `yolo_node`: reject anything closer
  than that (real cones never are).

### Planning fixes (`fsd_planning`)
- **Bootstrap gate:** lowered `min_confidence` 0.4 → **0.2** so the car can creep off
  the start line and begin mapping (only ~2 cone pairs are visible from a standstill).
- **Low-confidence deadlock (fixed after live report):** the explorer used to
  *dead-stop* when plan confidence dropped below the gate — which deadlocks (stopped
  → can't map more → still low → still stopped). It now **crawls** forward
  (`low_conf_speed=1.5 m/s`) on the best-guess path so it keeps mapping and recovers,
  matching `path_planning1` ("never dead-stop while exploring").

### New control features (ported from `path_planning1`'s pygame UI)
All wired as `std_msgs/Bool` topics mirroring the existing `/as/go`, `/as/emergency`:
- **`/as/stop`** STOP (resumable), **`/as/continue`** CONTINUE, **`/as/end`** END
  (finish the current lap, brake to a stop at the start line), **`/as/race`** manual
  RACE, **`/as/reset`** RESET, **`/as/pause`** PAUSE.
- **Obstacle handling** — `obstacle_mode` = `manual | lidar | both | off`, set at
  launch **and switchable live** via `/planning/obstacle_mode`. Manual = publish a
  `geometry_msgs/PointStamped` on `/planning/obstacle` (+ `/planning/clear_obstacle`);
  lidar = nearest `/scan` return in a forward corridor. The car brakes and holds on
  an obstacle ≤ 14 m ahead and resumes on CONTINUE. RViz marker on
  `/planning/obstacle_marker`; human status on `/planning/status`.
- **Mission select** — `/as/mission_select` (String) switches and **locks** the
  planner's mission (overrides `sim_signals`).
- **Skidpad figure-8** — `mission:=skidpad` drives the FSG two-circle figure-8
  (right circle CW then left CCW, warm-up then fast laps), anchored to the start
  pose (a self-intersecting figure-8 can't be recovered from cones reliably).
- **Keyboard control panel** — new node `control_panel` (`ros2 run fsd_bringup
  control_panel`): keys `A/G/M/F/S/C/O/X/E/R/P` + `1-4` (mission) + `D` (obstacle
  mode). Mirrors the original pygame keys. See [CONTROLS.md](CONTROLS.md).

### Launch args added (`sim_autonomy.launch.py`)
`obstacle_mode:=` (manual|lidar|both|off), `auto_race:=` (true keeps the old
auto-switch to racing; false waits for the RACE command).

### Files changed / added
| File | Change |
|---|---|
| `my_detection_package/.../yolo_node.py` | `min_range` filter |
| `my_detection_package/launch/sim_perception.launch.py` | `blue_class`/`yellow_class`/`conf`/`min_range` |
| `fsd_planning/.../planning_node.py` | all control commands, obstacle handling (3 modes, live-switchable), skidpad branch, crawl-on-low-confidence, mission lock |
| `fsd_planning/.../core/skidpad.py` | **new** — figure-8 geometry (unit-checked) |
| `fsd_bringup/.../control_panel.py` | **new** — keyboard TUI |
| `fsd_bringup/launch/sim_autonomy.launch.py` | `min_confidence`, `obstacle_mode`, `auto_race` |
| `fsd_planning/package.xml`, `fsd_bringup/setup.py` | `sensor_msgs`/`visualization_msgs` deps; `control_panel` entry point |

### Known limitations
- Skidpad circles run a touch tight (pure-pursuit cuts inside the 9 m radius), so
  laps switch slightly early — functional but tunable.
- Switching mission live changes planner behaviour but the Gazebo **track is fixed
  at launch**, so for a real run of a mission, launch the sim with that `track_type`.
