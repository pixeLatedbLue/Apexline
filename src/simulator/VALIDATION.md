# Validation instrumentation

The `track_monitor` node turns the simulator into a measurement tool. It does not
drive the car; it only watches `/odometry/wheels` and the known track layout, then
publishes ground-truth cones for comparison and a live score for the run.

This is how you check whether perception sees the cones correctly and whether the
path planner actually stays on track and gets faster.

## What it publishes

Ground truth (latched, in the `odom` frame so it lines up with the car):

| Topic | Type | Meaning |
|---|---|---|
| `/ground_truth/cones/blue` | geometry_msgs/PoseArray | true blue cone positions |
| `/ground_truth/cones/yellow` | geometry_msgs/PoseArray | true yellow cone positions |
| `/ground_truth/cones/orange` | geometry_msgs/PoseArray | true orange cone positions |
| `/ground_truth/cones_markers` | visualization_msgs/MarkerArray | the same cones, coloured, for RViz |
| `/ground_truth/centerline` | nav_msgs/Path | the track centerline |

Scoring:

| Topic | Type | Meaning |
|---|---|---|
| `/validation/lap_time` | std_msgs/Float32 | seconds for the lap just completed |
| `/validation/lap_count` | std_msgs/Int32 | laps completed |
| `/validation/cones_hit` | std_msgs/Int32 | running cone-hit (DOO) count |
| `/validation/off_course` | std_msgs/Bool | true while the car is off the track |
| `/validation/summary` | std_msgs/String | JSON with all of the above plus best lap and total time |

## How it works

The simulator writes the exact cone and centerline layout of each generated track to
disk (`map_layout_generated_*_layout.yaml` and `_cones.yaml`). The monitor reads the
newest one, maps it from world coordinates into the `odom` frame using the track start
pose (the sim anchors odom at the spawn point), and from then on compares the live car
pose against it.

- **Lap timing** is for the loop tracks (trackdrive, test_trackdrive): a lap is counted
  when the car leaves the start area and returns to it after driving a minimum distance.
  For acceleration it reports a single finish time at 75 m.
- **Cone hit (DOO)** is geometric: when the car center passes within `cone_hit_radius`
  (default 0.9 m) of a cone, that cone is counted once. This approximates a knocked cone
  without reading physics contacts. Tune the radius to the car width.
- **Off course** is true when the car is further than `off_course_distance` (default
  2.5 m) from the centerline.

## Run it

Source the simulator workspace, start the sim, then in another terminal:

```bash
ros2 launch simulator validation.launch.py
# watch the score:
ros2 topic echo /validation/summary
# in RViz set the fixed frame to odom and add the MarkerArray and Path displays
```

The monitor picks up the most recently generated track automatically. To point it at a
specific one, pass `generated_dir:=` or set the `cones_file` parameter.

## Notes

- `_layout.yaml` is new. Tracks generated before this change only have `_cones.yaml`, so
  the monitor still gives you ground-truth cones, lap timing, and cone hits, but the
  centerline and off-course check need a freshly generated track.
- The cone-hit check is proximity based, not a physics contact. For a stricter test,
  read the cone model poses from Gazebo and flag a cone once it moves from its spawn
  position. That can be added later.
