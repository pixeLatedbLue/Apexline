# Vehicle model: dynamics inputs and CAD body

The car is built from `urdf/fs_car.urdf.xacro` (chassis + four 18 inch wheels +
sensors + the Ackermann drive plugins). Two things are now tunable without editing
the URDF: the vehicle-dynamics values and whether the CAD body is shown.

## Vehicle-dynamics input box

Every value below is a launch argument. Set any of them when you start the sim and
the URDF is rebuilt with the new numbers, so you can sweep dynamics and feel the
difference. Pass them to either `simulator sim.launch.py` or directly to
`fs_vehicle spawn_vehicle.launch.py`.

| Argument | Default | What it changes |
|---|---|---|
| `mass` | 140 | chassis mass in kg (inertia scales with it) |
| `tire_mu` | 2.0 | tyre friction coefficient (grip) |
| `max_accel` | 4.0 | drive acceleration limit, m/s^2 |
| `max_decel` | 8.0 | braking deceleration limit, m/s^2 |
| `max_velocity` | 30.0 | top speed, m/s |
| `steering_limit` | 0.5 | max steer angle, rad |
| `wheel_radius` | 0.2286 | tyre radius, m (18 inch tyre) |
| `wheel_base` | 1.58 | front-to-rear axle distance, m |
| `chassis_width` | 1.6 | track width, m |
| `wheel_width` | 0.193 | tyre width, m |
| `use_cad_body` | true | show the CAD body (false = simple legacy mesh) |

Example:

```bash
ros2 launch simulator sim.launch.py track_type:=trackdrive mass:=150 tire_mu:=1.6 max_accel:=6.0
```

`wheel_radius` is applied everywhere it matters at once: the chassis ride height, the
wheel collision cylinders, the Ackermann odometry, and the drive plugin, so odometry
stays consistent with how far the car actually travels.

These are start-up values. Gazebo plugins read their settings when the model spawns,
so to try new dynamics you relaunch. A live-tuning panel (and a hand-driving mode) can
be added on top of this later.

## CAD body

`use_cad_body:=true` (the default) uses the real ITR27 chassis and tyre meshes from
`meshes/car/`. The meshes are visual only; the physics still uses the simple box and
cylinder collisions, so they do not slow the simulation down.

If the body or wheels look offset or rotated when the car spawns, the placement is set
in two spots and is meant to be nudged:

- Body position/rotation: `body_xyz` and `body_rpy` properties in `urdf/chassis.urdf.xacro`.
- Wheel rotation: `wheel_mesh_rpy` property in `urdf/wheels.urdf.xacro`.

The CAD is in millimetres and the URDF scales it by 0.001. Set `use_cad_body:=false` to
fall back to the original meshes at any time.
