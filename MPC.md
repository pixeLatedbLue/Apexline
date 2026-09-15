# MPC controller (phase C — vehicle-dynamics-aware control)

A model-predictive path tracker for the raceline, built as a ROS-agnostic core
(like the planning core) so it's unit-testable and tunable offline before it
touches ROS/Gazebo.

## Pieces

| File | What it is |
|---|---|
| [`core/vehicle_dynamics.py`](src/fsd_control/fsd_control/core/vehicle_dynamics.py) | kinematic + **dynamic** bicycle models, FS-estimate params, the linearisation the MPC uses |
| [`core/mpc.py`](src/fsd_control/fsd_control/core/mpc.py) | the LTV-MPC: linearise around the reference → QP (cvxpy/OSQP) → optimal (accel, steer) |
| [`core/harness.py`](src/fsd_control/fsd_control/core/harness.py) | standalone closed-loop sim (MPC vs the dynamic plant) + plots — the tuning loop |
| `test/test_vehicle_dynamics.py`, `test/test_mpc.py` | known-answer tests for the models, linearisation, and MPC behaviour |

## How it works

Each control step the MPC:
1. samples the **raceline** ahead of the car into a reference trajectory
   `[x, y, yaw, v]` over a horizon (default 20 steps × 0.05 s = 1 s preview);
2. **linearises** the kinematic bicycle around that reference (affine LTV model);
3. solves a **QP** minimising tracking error + input effort + input rate, subject
   to **steering / steering-rate / accel limits**, a **speed cap**, and a
   **friction-ellipse coupling** — the throttle available at each step is reduced
   by the lateral grip already used in the corner
   (`a_acc ≤ a_max·√(1 − (a_lat/μg)²)`), so it can't accelerate past the grip
   limit mid-corner (full braking is always kept). This is the explicit
   longitudinal↔lateral coupling of a "dual long+lat" MPC;
4. applies the first `(accel, steer)`, re-solves next step (receding horizon).

The **prediction model is kinematic** (robust, no low-speed singularity — the
standard FS choice), but it is evaluated against the **dynamic bicycle plant**
(lateral velocity, yaw rate, linear tyre model), so VD effects are faithfully in
the loop. The dynamic model is the prediction-model upgrade path once validated.

## Vehicle params (FS ESTIMATES — replace with measured values)

In `BicycleParams`: mass 230 kg, lf 0.80 / lr 0.78 m (L = 1.58), Iz 130 kg·m²,
Cf 50k / Cr 55k N/rad (mild understeer), μ 1.5. **All TODO** — drop in the VD/CAD
team's numbers and the whole controller updates.

## Run the offline harness + auto-tune

```bash
# cvxpy needs numpy>=2, but the ROS stack needs numpy<2 (cv_bridge) -> use a venv,
# don't install cvxpy into the ROS environment:
python3 -m venv ~/mpcenv --system-site-packages
~/mpcenv/bin/pip install "numpy>=2" cvxpy osqp matplotlib
~/mpcenv/bin/python -m fsd_control.core.harness       # AUTO-TUNE (sweep) then run+plot best
~/mpcenv/bin/python -m fsd_control.core.harness run   # just run the current default weights
~/mpcenv/bin/python -m fsd_control.core.harness tune  # just the weight sweep
colcon test --packages-select fsd_control             # model + MPC unit tests (in the ROS env)
```

On the **first run**, the default mode sweeps the key weights (`rd_steer` for
steering smoothness, `q_pos` for tracking aggressiveness), scores each by
cross-track error + steering oscillation + feasibility, prints a ranked table,
and tells you the best `MpcWeights` to paste in — a basic tune without guessing.

The shipped defaults are already **stability-biased** (strong `rd_steer=8`,
`terminal_scale=10`) so the first run tracks smoothly rather than chattering;
the sweep refines from there. Metrics printed: `rms_lat` (RMS cross-track, m),
`max_lat`, `reversals/s` (steering oscillation), `infeasible%`.

## ROS node

[`mpc_control_node`](src/fsd_control/fsd_control/mpc_control_node.py) wraps the core
as a drop-in for `control_node`: it tracks `/planning/path` + odom, gates on the AS
state, and publishes `/actuator/{steering_angle,throttle,brake}`. The VD params and
**every MPC weight are ROS parameters**, so the harness tune drops straight in.
Run it in the sim:

```bash
ros2 launch fsd_bringup sim_autonomy.launch.py control:=true controller:=mpc
```

## Status & next steps

- **Built:** models, MPC, harness + auto-tune, tests, and the ROS node + launch
  wiring. Validate/tune with the harness (in the `numpy>=2` venv above — cvxpy can't
  share the ROS `numpy<2` env), paste the weights onto `mpc_control_node`, then run
  in the sim with `controller:=mpc`.
- **Real-time on the Jetson:** the QP is rebuilt each solve (fine for dev/sim, too
  slow for 50 Hz on target). Move to error-coordinates with cvxpy `Parameter`s
  (DPP) or raw OSQP so it compiles once and warm-starts. Until then, run the node
  at a lower `control_rate` (e.g. 20 Hz) and watch the solve time.
