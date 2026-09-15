# Exact hardware for the final DC car — with the rule that mandates each part

Week 1, item 3. Derived from FB2027 Rules V1.2 (T14, T15, T11, IN6) and from what the
software already assumes (`ARCHITECTURE.md`, `fsd_drivers`, `can_adapter`).

Status key: **have** = already selected/integrated in the stack · **choose** = category
mandated, part not chosen · **buy** = mandatory purchase of a standard unit ·
**build** = must be designed and made by the team.

---

## A. Autonomous System Computer and sensing

| # | Part | Spec / candidate | Mandated by | Status |
|---|---|---|---|---|
| A1 | **ASC — compute** | NVIDIA Jetson Orin Nano (the stack's target; YOLO + EKF + MPC run on it) | design choice; must run all T14.10 missions | **have** (in ARCHITECTURE) |
| A2 | **LiDAR** | 32-channel 360° (sim model). Real candidates: Ouster OS1-32 / Hesai XT32 / Livox HAP. Must be **Class 1 eye-safe** — bring the certificate (IN6.1.1). | T11.11 sensor rules; IN6.1.1 legislation proof | **choose** |
| A3 | **Front camera** | Global-shutter, ≥60 fps at racing speed. RealSense D435/D455 referenced in docs. Mount pose handled by TF (perception is mount-agnostic — see `tor27-perception-accuracy`). | design | **choose** |
| A4 | **INS (IMU + GNSS)** | **SBG Ellipse-N** — driver integrated (`fsd_drivers/sbg.launch.py`, `sbg_ellipse_n.yaml`). GNSS antenna still to fit. | design; EKF input | **have** driver, **buy** antenna |
| A5 | **Wheel-speed sensors** (×4 or ×2 rear) | Hall / inductive on hub; feeds odometry via rear ECU over CAN | odometry; D2.6.2 speed compliance | **choose** |
| A6 | **Steering-angle sensor** | Absolute encoder on column/rack; feeds front ECU over CAN | steering feedback; T14.10.2 inspection mission (sine wave) | **choose** |
| A7 | **Brake-pressure sensors** (front + rear circuits) | 0–100 bar analogue; **hard-wired to BSPD** *and* on CAN | T14.4.1 (SDC closes only with brake pressure built), T15.3.1 self-check, T11.6 BSPD | **choose** |
| A8 | Ethernet switch / USB3 hub | LiDAR (UDP) + camera + INS into the Jetson | wiring | **choose** |

## B. Actuation

| # | Part | Spec | Mandated by | Status |
|---|---|---|---|---|
| B1 | **Steering actuator** | Motor on column or rack with clutch/decoupler. Must allow **manual steering with no release steps when ASMS is off** (T14.6.2). Actuate only in R2D / AS Emergency (T14.6.1). Power switched by LVMS + ASMS (T14.5.4). If decoupled, mechanism must never block manual operation (T14.7.1). | T14.5.4, T14.6, T14.7 | **build** |
| B2 | **Service-brake actuator** (ASB) | Applies hydraulic pressure for normal autonomous braking. Manual pedal always works; **highest pressure wins** (T15.1.4). Master cylinders not in series (T15.1.5). | T15.1 | **build** |
| B3 | **EBS — emergency brake** | **Passive, mechanical energy storage only** — pneumatic cylinder + reservoir or spring-applied. Loss of electrical power ⇒ brakes apply (T15.2.1). ≥10 m/s² average, ≤200 ms reaction, ≥half performance after one failure (T15.4). | T15.2, T15.4 | **build** |
| B4 | **EBS supply relay chain** | EBS supplied by LVMS + ASMS + the NO contact of the manual-bypass relay + an SDC-fed relay parallel to the AIRs, **not delayed** (T15.2.2). | T15.2.2 | **build** |
| B5 | **Two ASB deactivation points** | Mechanical, no power, near each other, in surface envelope, near ASMS or top-front centreline, cone-strike protected, ≤2 push/pull/turn actions with the order printed next to them, marked **"Brake release"**, **red handle**. | T15.1.7–8 | **build** |
| B6 | Throttle / torque request path | Torque request to inverter over CAN (`can_adapter` → rear ECU). APPS/BSE plausibility in the VCU (T11.8 / EV2.3 equivalent). | powertrain rules | **have** (software), **check** VCU |

## C. Safety electronics

| # | Part | Spec | Mandated by | Status |
|---|---|---|---|---|
| C1 | **RES — Remote Emergency System** | **Standard unit, must be purchased** — remote + vehicle module. E-stop opens SDC; "Go" starts the mission. Spec document "on the website"; FB lists *RES Guidelines V1-0* in Resources (login-walled). | T14.3.1–2 | **buy** |
| C2 | **RES SDC relay + manual-bypass relay** | RES relay in series in SDC (T14.3.4). Bypassed in manual by a **NC relay supplied by the ASMS** with a **safety-certified forcibly-guided / mirrored NO contact** in series with the ASMS (T14.3.5). Antenna unobstructed (T14.3.6). | T14.3.4–6 | **build** — the forcibly-guided relay is a specific safety-rated part, e.g. Phoenix/Finder/Omron safety relay |
| C3 | **ASMS — Autonomous System Master Switch** | Rotary master switch per T11.2, in a **blue circle ≥50 mm** on high-contrast background, marked **"AS"**, with **lockout/tagout**. Switches power to all steering + brake actuators (relay allowed). Detachable key/handle (A6.7.4). | T14.5 | **buy** switch, **build** panel |
| C4 | **ASB functional-safety PCB** | **One dedicated PCB** implementing EBS initial self-check + continuous monitoring of ASB and its SCS (T15.3.1–3). Not the Jetson. Drives the safe-state transition (T15.3.4–5). | T15.3.3 | **build** |
| C5 | **3 × ASSI lights** | Yellow + blue, continuous/flashing per T14.9.1, 2–5 Hz 50 % duty. Positions per T14.9.2 (two sides behind cockpit; one rear on centreline above brake light). Whole surface of ≥1 visible from any angle at 1.6 m within 3 m (T14.9.3). Per T11.10. **May do nothing else.** | T14.9 | **build** |
| C6 | **AS Emergency buzzer** | 1–5 Hz, 50 % duty, **80–90 dBA at 2 m**, 8–10 s. | T14.9.5 | **buy** |
| C7 | **AMI — Autonomous Mission Indicator** | Display readable standing beside the ASMS showing selected mission; on dashboard or next to ASMS. | T14.10.4–5 | **build** |
| C8 | **Mission selector** | Physical selector — mission must be selectable **without an external device** (no laptop at the start line, D2.5.1). | T14.10.3, D2.5.1 | **build** |
| C9 | **Official data logger interface** | Logger is provided by officials; team provides mounting, power, and the two CAN/signal sets (T14.2.2). Spec not yet published. | T14.2 | **wait** for spec |
| C10 | **Shutdown-circuit integration** | SDC chain: LVMS, ASMS, TSMS, 3 shutdown buttons, BOTS, IMD, inertia switch, BSPD, AMS, **RES relay**. De-energised = open. AS may close it only under T14.4.1 conditions. | T14.4, EV6, T11 | **build** (EV team + ASR) |

## D. Vehicle interface

| # | Part | Spec | Status |
|---|---|---|---|
| D1 | **Front ECU** | Steering actuator + front brake actuation; reads steering angle + brake pressure; CAN | **choose** |
| D2 | **Rear ECU / VCU** | Torque to inverter + rear brake; reads wheel speed; CAN | **choose** |
| D3 | **CAN transceiver on the Jetson** | `ros2_socketcan` on `can0` @ 500 kbit/s (`can_adapter` docstring). USB-CAN or Jetson native CAN. | **have** software, **choose** hardware |
| D4 | **LV power** | Jetson (~25 W) + LiDAR (~15–20 W) + INS + camera + ASSI + relays from the LV system, switched appropriately by LVMS/ASMS | **build** |

## E. Bring to AS Inspection (IN6.1.1)

- Datasheets for every perception sensor (A2, A3, A4)
- **Laser-safety / legal-compliance document for the LiDAR**
- RES remote
- Printed ASF
- Tools to open AS covers
- Printed rule-question answers if any

---

## What is still genuinely unchosen
LiDAR model · camera model · wheel-speed and steering-angle sensor parts · brake-pressure
sensors · both ECUs · the safety relay part number · EBS architecture (pneumatic vs
spring) · steering actuator motor. Everything in section C except C1 and C6 is a
design-and-build item and belongs in the ASF and FMEA.
