# Runtime controls & features

How you drive and command the autonomy stack at runtime — the RES/mission buttons,
the obstacle feature, and the keyboard control panel. These were ported from the
original `path_planning1` pygame UI. For the on-car CAN topic contract see
[INTERFACE.md](INTERFACE.md); for what changed see [CHANGELOG.md](CHANGELOG.md).

## The keyboard control panel

A tiny terminal UI that maps single keypresses to the command topics below — the
ROS equivalent of the pygame viewer's keyboard. Run it in **its own terminal** (it
needs a TTY, so it is not part of a launch file):

```bash
source /opt/ros/jazzy/setup.zsh && cd ~/Desktop/TOR27_dv && source install/setup.zsh
ros2 run fsd_bringup control_panel
```

| Key | Action | Topic published |
|---|---|---|
| `A` | ASMS on/off (toggle) | `/as/asms_on` |
| `G` | GO (start the mission; unlocks 5 s after Ready) | `/as/go` |
| `M` | RACE — switch to the raceline on the next completed lap | `/as/race` |
| `F` | END — finish this lap, brake to a stop at the start line | `/as/end` |
| `S` | STOP — coast to a hold (resume with CONTINUE) | `/as/stop` |
| `C` | CONTINUE — resume after STOP or a cleared obstacle | `/as/continue` |
| `O` | drop an OBSTACLE a few m ahead of the car | `/planning/obstacle` |
| `X` | clear the manual obstacle | `/planning/clear_obstacle` |
| `E` | EMERGENCY (EBS hard stop) | `/as/emergency` |
| `R` | RESET the planning state | `/as/reset` |
| `P` | PAUSE on/off (toggle) | `/as/pause` |
| `1 2 3 4` | MISSION: acceleration / skidpad / autocross / trackdrive | `/as/mission_select` |
| `D` | OBSTACLE detection mode: cycle `manual → lidar → both → off` | `/planning/obstacle_mode` |
| `Q` / Ctrl-C | quit the panel | — |

The panel's status line shows `[AS state | mission | obstacle-mode]` plus the last
action and the planner's live status (`/planning/status`).

Every one of these is just a topic, so you can drive the stack without the panel:

```bash
ros2 topic pub --once /as/stop  std_msgs/msg/Bool "{data: true}"
ros2 topic pub --once /planning/obstacle geometry_msgs/msg/PointStamped \
  "{header: {frame_id: 'base_link'}, point: {x: 8.0, y: 0.0}}"
ros2 topic pub --once /planning/obstacle_mode std_msgs/msg/String "{data: 'both'}"
```

## Command topics

| Topic | Type | Effect |
|---|---|---|
| `/as/stop` | Bool | coast to a stop and hold (resumable with CONTINUE) |
| `/as/continue` | Bool | resume from STOP, or from an obstacle hold once the path is clear |
| `/as/end` | Bool | finish the current lap, then brake to a stop **at the start line** |
| `/as/race` | Bool | (when `auto_race:=false`) switch to racing on the next completed lap |
| `/as/reset` | Bool | reset the planner (map, mode, laps, requests) |
| `/as/pause` | Bool | freeze / unfreeze the car |
| `/as/mission_select` | String | switch + **lock** the mission (overrides `sim_signals`) |
| `/planning/obstacle` | PointStamped | place an obstacle (frame `base_link` = relative to the car, else world/odom) |
| `/planning/clear_obstacle` | Bool | remove the manual obstacle |
| `/planning/obstacle_mode` | String | `manual` \| `lidar` \| `both` \| `off` (live) |

Status/feedback the stack publishes: `/as/state` (AS state string),
`/planning/status` (human-readable driving status), `/planning/obstacle_marker`
(RViz marker for a blocking obstacle), `/planning/path` (the line being driven).

## Obstacle detection

When an obstacle is within `obstacle_detect_dist` (14 m) **ahead** of the car, the
planner brakes and holds, and only resumes on **CONTINUE** once the path is clear.
Four modes, set with `obstacle_mode:=` at launch or `D` / `/planning/obstacle_mode`
live:

- **`manual`** — you place obstacles by hand (the `O` key / `/planning/obstacle`).
- **`lidar`** — auto-detect: the nearest `/scan` return inside a narrow forward
  corridor (cones sit outside the corridor) is treated as an on-track obstacle.
- **`both`** — manual placement **and** LiDAR auto-detection.
- **`off`** — obstacle handling disabled.

## Missions

`acceleration`, `skidpad`, `autocross`, `trackdrive`. Set at launch with
`mission:=`, or switch live with keys `1-4`. **Trackdrive/autocross** map in
perception mode then race the raceline. **Skidpad** drives the FSG figure-8 (right
circle then left, warm-up laps then fast). **Acceleration** runs the straight then
brakes.

> The Gazebo **track is chosen at launch** (`track_type:=`). Switching mission live
> changes the planner's behaviour but not the loaded track, so for a real run of a
> mission, launch the sim with the matching `track_type`.

## How to run (simulator)

Two terminals (zsh — source `setup.zsh`, not `.bash`):

```bash
# Terminal A — the sim (headless, realistic cones)
ros2 launch simulator sim.launch.py track_type:=trackdrive gz_headless:=true render_mode:=high

# Terminal B — the autonomy stack + RViz
ros2 launch fsd_bringup sim_autonomy.launch.py mission:=trackdrive \
  model_path:=$PWD/install/my_detection_package/share/my_detection_package/best.pt

# Terminal C (optional) — the control panel
ros2 run fsd_bringup control_panel
```

Useful `sim_autonomy.launch.py` args: `obstacle_mode:=manual|lidar|both|off`,
`auto_race:=true|false`, `control:=true controller:=pid|mpc`, `metrics:=true`,
`launch_rviz:=false`, `run_perception:=false`. Skidpad: launch both with
`track_type:=skidpad` / `mission:=skidpad`.
