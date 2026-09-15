# MPC Tuning & Vehicle-Dynamics Guide

How to turn the MPC racing controller from "runs on FS estimates" into "tuned to
*our* car." Written for the VD team + whoever owns control. Every parameter here
maps to an exact line in the code so theory connects to what you actually edit.

> **Status:** the controller (`fsd_control/core/mpc.py` + `mpc_control_node.py`)
> is a working **LTV-MPC** solved with OSQP (~2 ms/solve). It races today on
> *estimated* vehicle parameters. This doc is the checklist to replace those
> estimates with measured values and tune the weights.

---

## 1. The mental model — three layers you tune

| Layer | What it is | Where it lives | Who owns it |
|---|---|---|---|
| **Vehicle model** | what the MPC predicts the car will do | `core/vehicle_dynamics.py` `BicycleParams` | **VD team (measure)** |
| **Control formulation** | model + goals → a solvable QP | `core/mpc.py` `solve()` | Controls (understand, rarely edit) |
| **Tuning** | weights trading "hug the line" vs "stay smooth" | `core/mpc.py` `MpcWeights` | Controls (tune with harness) |

You mainly touch **Layer 1 (measure)** and **Layer 3 (tune)**. Layer 2 is already built.

---

## 2. The key nuance: two models, different needs

The MPC **predicts** with the **kinematic** bicycle (`kinematic_linearize`, robust
at all speeds). It **only** needs *geometry + actuator limits + friction* to run.
The **dynamic** bicycle (tyre model) is the "truth" plant the offline harness
integrates, and is what you'd switch the *prediction* to for near-grip-limit racing.

**So prioritise measurements by what the live MPC actually uses:**

- **Tier 1 (the live kinematic MPC depends on these directly):** `L`, `max_steer`, `max_steer_rate`, `max_accel`, `max_decel`, `mu`.
- **Tier 2 (dynamic plant / harness fidelity, and needed if you upgrade prediction to dynamic):** `m`, `Iz`, `Cf`, `Cr`, `lf`, `lr`.

---

## 3. Vehicle-Dynamics parameters — measure & fill in

All in **`src/fsd_control/fsd_control/core/vehicle_dynamics.py`** (`BicycleParams`).
They are also exposed as ROS params on `mpc_control_node` (see §6) so a measured
set drops in **without code changes**.

| Param | Line | Current (estimate) | Units | How to measure | Measured value |
|---|---|---|---|---|---|
| `m` | :26 | 230.0 | kg | corner-weight scales (incl. driver) | ☐ ______ |
| `lf` | :27 | 0.80 | m | CG→front axle: `lf = L·(W_rear/W_total)` from axle weights | ☐ ______ |
| `lr` | :28 | 0.78 | m | `lr = L − lf` | ☐ ______ |
| `L` (=lf+lr) | prop | 1.58 | m | tape measure, axle to axle | ☐ ______ |
| `Iz` | :29 | 130.0 | kg·m² | CAD mass properties, or bifilar-pendulum swing test | ☐ ______ |
| `Cf` | :31 | 50000 | N/rad | tyre data (FSAE **TTC**), or skidpad system-ID | ☐ ______ |
| `Cr` | :32 | 55000 | N/rad | ditto (keep `Cr ≳ Cf` for mild understeer) | ☐ ______ |
| `mu` | :33 | 1.5 | – | skidpad max lateral g: `mu ≈ a_y,max / g` | ☐ ______ |
| `max_steer` | :36 | 0.49 | rad | rack travel × steering ratio (road-wheel angle) | ☐ ______ |
| `max_steer_rate` | :37 | 4.0 | rad/s | steering actuator bench test (lock-to-lock time) | ☐ ______ |
| `max_accel` | :38 | 4.0 | m/s² | motor torque map ÷ (m·r_wheel), or GPS accel run | ☐ ______ |
| `max_decel` | :39 | 8.0 | m/s² | brake test, peak decel (≤ `mu·g`) | ☐ ______ |

**Sanity checks after you fill these in:**
- `understeer_gradient()` (`vehicle_dynamics.py:122`) should be **> 0** (understeer). If negative, re-check `Cf/Cr` and `lf/lr`.
- `max_decel ≤ mu·g` and `√(max_accel² + a_lat²) ≤ mu·g` — you can't out-brake/accelerate the tyres.
- `max_steer` in **road-wheel** radians, not steering-wheel.

---

## 4. What each thing you must understand does (VD → MPC)

- **Slip angle & cornering stiffness (`Cf`, `Cr`):** lateral tyre force ≈ `C·α` in the linear region. Sets how the car responds to steer at speed (the dynamic model, `dynamic_continuous`, `vehicle_dynamics.py:84`).
- **Friction ellipse (`mu`):** total grip is shared between longitudinal and lateral. The MPC enforces this as a per-step accel cap: `a_acc = max_accel·√(1 − (a_lat/(mu·g))²)` — **`mpc.py:206-211`**. Grip used cornering isn't available to throttle. `mu` is the single biggest "how fast dare we corner" knob.
- **Kinematic vs dynamic:** kinematic (`z=[x,y,yaw,v]`) ignores tyre slip — fine for prediction, robust. Dynamic (`z=[x,y,yaw,vx,vy,r]`) captures slip/yaw — needed to push the last ~10% at the limit.

**Read:** Rajamani, *Vehicle Dynamics and Control*, Ch. 2–3 (the code cites it). Milliken & Milliken, *Race Car Vehicle Dynamics* for racing depth.

---

## 5. The control formulation (understand, don't rewrite)

`MpcController.solve()` (`mpc.py:118`) each tick:
1. Linearises the kinematic bicycle around the reference → `z⁺ = A z + B u + g` (`kinematic_linearize`, `mpc.py:196`).
2. Builds a **QP**: cost = tracking (`Q`) + input effort (`R`) + input **rate** (`Rd`) + terminal (`Qf`); constraints = dynamics, actuator/rate limits, friction-ellipse accel cap, and a **soft** speed cap (slack keeps it feasible at hot corner entry — see the comment in `solve()`).
3. Solves with **OSQP** (`min ½xᵀPx+qᵀx s.t. l≤Ax≤u`), applies `u[0]`, repeats.

**Horizon & step:** `horizon=20`, `dt=0.05` (`mpc.py:91-92`) → looks **1.0 s** ahead. Longer horizon = more anticipation, more compute.

**Read:** Borrelli, Bemporad, Morari, *Predictive Control for Linear and Hybrid Systems* (free PDF) — Ch. 1–3 is enough. Gentle intro: MathWorks "Understanding Model Predictive Control" videos. Solver: skim the **OSQP** docs to recognise `P, q, A, l, u`.

---

## 6. Tuning workflow (this is what you'll actually do)

Weights live in **`MpcWeights` (`mpc.py:78-85`)** and are ROS params on
`mpc_control_node` (`mpc_control_node.py:74-81`), so tunes drop in live.

| Weight | Line | Default | Effect | Turn UP when… |
|---|---|---|---|---|
| `q_pos` | :78 | 2.0 | x,y line-tracking | car cuts corners / runs wide |
| `q_yaw` | :79 | 1.0 | heading tracking | car's heading lags the line |
| `q_v` | :80 | 0.5 | speed tracking | not holding target speed |
| `r_steer` | :82 | 0.3 | penalise big absolute steer | darty steering |
| `rd_steer` | :84 | 8.0 | **penalise steer *rate* — the anti-oscillation knob** | steering chatters/oscillates |
| `terminal_scale` | :85 | 10.0 | terminal weight → stability | end-of-horizon instability |

**The loop:**
1. Put measured VD params into `BicycleParams`.
2. Run the offline harness — it auto-sweeps weights against the **dynamic** plant and scores each:
   ```
   cd ~/Desktop/TOR27_dv && source install/setup.zsh
   python3 -m fsd_control.core.harness       # prints rms_lat, steer reversals/s, infeasible%; saves mpc_harness.png
   ```
3. Read the metrics: **`rms_lat`** (lateral error, ↓ good), **reversals/s** (steering smoothness, ↓ good), **infeasible%** (must be ~0).
4. Paste the best `q_pos`/`rd_steer` into `MpcWeights` (the harness prints the line to paste).
5. Validate in sim: `zsh run_world.sh 200 lc_on trackdrive "control:=true controller:=mpc"`.

**Rule of thumb:** start **conservative** (high `rd_steer`, moderate `q_pos`) so it's smooth, then raise `q_pos` for aggressiveness until `reversals/s` climbs — that's your ceiling.

---

## 7. Known gaps to close (from the last sim test)

- **Mapping-lap pace:** the MPC can be slow/inconsistent tracking the short *local* explore path (`mpc_control_node.py` `closed=False` branch). Tune `explore_speed` / the local speed cap.
- **Fair A/B vs pure-pursuit:** every sim launch is a *different random track* (`seed` in `sim.launch.py`). Use a **fixed seed** to compare controllers on the same track.
- Pure-pursuit is still the racing **default**; MPC is opt-in (`control:=true controller:=mpc`) until it's tuned to reliably beat it.

---

## 8. Later: upgrade to MPCC (contouring)

Everything above is *tracking* MPC (follows a fixed raceline). **MPCC** parametrises
the raceline by arc length, makes **progress** a state, and optimises *maximise
progress − contouring/lag error* with corridor constraints — so the car finds its
**own** optimal line. This is AMZ's approach.

**Read:** Liniger, Domahidi, Morari, *"Optimization-based autonomous racing of 1:43
scale RC cars"* — the MPCC blueprint.

---

## Suggested learning order
1. **VD:** measure Tier-1 params (§3), learn slip angle + friction ellipse (§4).
2. **MPC basics:** Borrelli Ch. 1–3 (§5).
3. **Tune:** run the harness loop (§6).
4. **Then:** dynamic-model prediction + MPCC (§8).
