# Software / embedded interface

The autonomy software runs on the Jetson and talks to the rest of the car only
through the ROS 2 topics below. The embedded team owns CAN: their job is to bind
these topics to CAN frames in both directions. The software does not need to know
any CAN ids, byte layouts, or bit rates.

`fsd_control/fsd_control/can_adapter.py` is a working reference of this binding
(it uses `can_msgs/Frame` on `/to_can_bus` and `/from_can_bus`, which
`ros2_socketcan` bridges to `can0`). The embedded team can use it as-is and just
fill in the ids/scaling, or replace it with their own node. Either way, the topic
contract below is what matters.

## Software publishes (embedded sends these to the VCU / ECUs over CAN)

| Topic | Type | Units / range | Meaning |
|---|---|---|---|
| `/actuator/steering_angle` | std_msgs/Float64 | radians | target road-wheel steering angle |
| `/actuator/throttle` | std_msgs/Float64 | 0.0 to 1.0 | drive demand (map to motor torque / current) |
| `/actuator/brake` | std_msgs/Float64 | 0.0 to 1.0 | brake demand |
| `/as/state` | std_msgs/String | text | AS state, for the ASSI lights, AMI, and logging |

## Software consumes (embedded provides these from CAN)

| Topic | Type | Units | Meaning |
|---|---|---|---|
| `/vehicle/speed` | std_msgs/Float64 | m/s | vehicle / wheel speed (from the motor controller) |
| `/as/asms_on` | std_msgs/Bool | | ASMS switch state |
| `/as/go` | std_msgs/Bool | | RES "Go" signal (start the mission) |
| `/as/emergency` | std_msgs/Bool | | EBS / emergency active (latches a stop in software too) |
| `/as/ts_active` | std_msgs/Bool | | tractive system live (AIRs closed / engine running) |
| `/as/brakes_engaged` | std_msgs/Bool | | service/EBS brakes applied (AS readiness, T14.4) |
| `/as/asb_ok` | std_msgs/Bool | | ASB self-checks passed |

The AS state machine arms (Ready -> R2D) only when `ts_active`, `brakes_engaged`,
and `asb_ok` are true (plus `/as/localization_ok` from `localization_monitor`).
`can_adapter` decodes these from spare status-frame bits (placeholders — map them
to your `.dbc`). For bench testing without the car, launch `fsd_planning` with
`require_safety_checks:=false`. `can_adapter` also runs a liveness watchdog that
latches `/as/emergency` if valid status frames stop arriving (T11.9).

Optional, if the ECUs report them, the software can use them later:
`/vehicle/steering_angle` (rad) and `/vehicle/brake_pressure` (bar).

## Runtime mission-control commands (control panel / RES)

Beyond the CAN signals above, `fsd_planning` accepts runtime driving commands —
issued in the sim by the keyboard control panel (`ros2 run fsd_bringup
control_panel`), and on the car by the RES / dashboard / AMI. Most are
`std_msgs/Bool` mirroring `/as/go`: **`/as/stop`**, **`/as/continue`**,
**`/as/end`** (finish the lap, stop at the start line), **`/as/race`**,
**`/as/reset`**, **`/as/pause`**; plus **`/as/mission_select`** (String) and the
obstacle topics **`/planning/obstacle`** (`geometry_msgs/PointStamped`),
**`/planning/clear_obstacle`** (Bool), and **`/planning/obstacle_mode`** (String,
`manual|lidar|both|off`). Full reference: [CONTROLS.md](CONTROLS.md).

## Sensors that connect straight to the Jetson (not CAN)

| Device | Topics | Node |
|---|---|---|
| Intel RealSense (stereo + depth) | `/camera/color_image`, `/camera/depth_image`, `/camera/color_info` | `camera_node` |
| SBG Ellipse-N (IMU now, GNSS later) | `/imu/data` (and `/gps/fix` once the antenna is fitted) | `sbg_driver` |

LiDAR and RES are not present yet. When the RES arrives its "Go" and emergency
signals come in through `/as/go` and `/as/emergency` (driven by CAN / hardware,
per the rules the RES is hardwired into the shutdown circuit, not the Jetson).

## Safety critical signals

The control commands (`/actuator/*`) and the AS signals (`/as/*`) are safety
critical (FS Rules T11.9). On the CAN side the embedded team must add a checksum,
a rolling counter, and a receive timeout, and drive the car to its safe state on
loss, corruption, or a delay over 500 ms. In software, `control_node` already
brakes on `/as/emergency` and on a `/cmd_vel` timeout.

## Testing the software without CAN

Launch with `use_can:=false` so the CAN adapter does not start, then drive the
topics by hand, for example:

```bash
ros2 topic pub --once /as/asms_on std_msgs/Bool "{data: true}"
ros2 topic pub --once /as/go std_msgs/Bool "{data: true}"
ros2 topic pub /vehicle/speed std_msgs/Float64 "{data: 3.0}"     # fake speed
ros2 topic echo /actuator/steering_angle                          # watch outputs
```
