# System architecture (FS Rules 2026)

This describes how data flows through the driverless car and where each device
sits, grounded in the 2026 rules (T11 Electrical, T14 Autonomous System, T15 ASB,
EV6 Shutdown Circuit). It assumes an electric car (TS, AIRs). For a combustion
car the same structure holds, with AIRs replaced by the fuel-pump relay and "TS
active" meaning the engine is running (T14.1.2).

The system has three layers. The most important point: the **safety layer is
hardwired and does not pass through the Jetson**. The Jetson computes and asks to
drive; it can never override the safety circuit.

## Layer 1 - sensing and compute (Jetson Orin Nano)

The Jetson Orin Nano is the Autonomous System Computer (ASC). It does perception,
localization, planning, and control. High-bandwidth sensors connect to it
directly, each over its own interface (not over CAN):

| Sensor | Interface to Jetson | Used for |
|---|---|---|
| LiDAR | Ethernet (UDP) | cone detection from the point cloud |
| Stereo camera | USB3 or GMSL | cone detection (YOLO) and depth |
| SBG Ellipse-N (INS: IMU + GNSS) | USB / RS-232 serial | localization EKF; IMU now, GPS once the GNSS antenna is fitted |

The Jetson runs the TOR27_dv software: `my_detection_package` (perception),
`fsd_localization` (EKF), `fsd_planning` (planner + AS state logic),
`fsd_control` (speed PID + steering), `fsd_drivers` (SBG), and `can_adapter`
(the CAN interface). It outputs target steering, target speed/torque, and brake
requests.

## Layer 2 - vehicle control over CAN

The Jetson talks to the car's ECUs over the CAN bus. Recommended split (confirm
your ECUs' real roles, it changes the CAN map):

- **Front ECU**: steering actuator and front brake actuation; reads the steering
  angle and brake pressure sensors.
- **Rear ECU**: motor / inverter torque (the powertrain) and rear brake; reads
  wheel speed.

Proprioceptive sensors therefore reach the Jetson the other way round, through the
ECUs and back over CAN:

| Sensor | Path | Used for |
|---|---|---|
| Wheel speed | sensor to rear ECU to CAN to Jetson | odometry, closed-loop speed control |
| Steering angle | sensor to front ECU to CAN to Jetson | steering feedback |
| Brake pressure | sensor to BSPD (hardwired) and to CAN | BSPD safety, and the AS needs it to close the SDC (T14.4) |

### CAN messages and priority

Any signal that influences the SDC, wheel torque, steering, braking, or the
mission/AS indicators is a System Critical Signal (SCS, T11.9). Digital SCS sent
over CAN must carry a checksum and a rolling counter, and the receiver must time
them out. Loss, corruption, or a delay over 500 ms must drive the system to its
safe state (T11.9.2.d, T11.9.4). Suggested CAN priority, highest first:

1. Safety and state: SDC status, EBS status, AS state.
2. Control commands (SCS): steering target, torque/throttle, brake target.
3. Feedback (SCS): wheel speed, steering angle, brake pressure.
4. Telemetry and the official data logger (T14.2).

`can_adapter` in `fsd_control` is the single node that owns this map. It sends the
control commands and reads back the feedback and the AS signals.

## Layer 3 - safety (hardwired shutdown circuit)

This layer is independent of the Jetson and fails safe (loss of power opens it).
It is built from the rule-mandated devices:

- **Shutdown Circuit (SDC)** (EV6.1, T14.4): a series chain of the master
  switches (LVMS, ASMS, TSMS), three shutdown buttons (T11.4), the brake-over-travel
  switch (BOTS), the insulation monitor (IMD), the inertia switch (T11.5), the
  BSPD (T11.6), the accumulator management system (AMS), and the RES relay. The
  SDC carries the power to the AIR coils. If it opens, the AIRs open (TS off) and
  the EBS triggers. De-energized always means open.
- **Emergency Brake System (EBS)** inside the ASB (T15): passive, with mechanical
  energy storage (typically a pneumatic accumulator). Electrical power loss leads
  directly to braking. Reaction under 200 ms, average deceleration over 10 m/s
  squared (T15.4). Its functional-safety logic lives on a single dedicated PCB
  (T15.3.3), not on the Jetson.
- **Remote Emergency System (RES)** (T14.3): a purchased unit. The remote e-stop
  opens the SDC; the "Go" button starts the selected mission. Its vehicle module
  is wired into the SDC.
- **ASMS** (T14.5): rotary master switch marked "AS", blue. It switches the power
  to all steering and brake actuators. With it off, sensors and the Jetson may
  stay on but no AS actuation is possible.

The Jetson's only authority here is to **request closing the SDC** when its checks
pass (mission selected, ASMS on, brake pressure built up). It cannot keep the car
running if any safety element opens the circuit.

### AS state machine (T14.8)

`AS Off -> AS Ready -> AS Driving -> AS Finished`, with `AS Emergency` reachable
whenever the EBS is activated. R2D is only entered by the RES "Go" signal after at
least 5 s in AS Ready, and the car must not move until 3 s in AS Driving. The
software AS state in `fsd_planning` mirrors this, and must be kept consistent with
the hardware (ASMS, EBS, SDC) which `can_adapter` brings in as `/as/asms_on`,
`/as/go`, `/as/emergency`.

### Indicators and logging

- Three **ASSI** status lights (two behind the cockpit, one at the rear) show the
  AS state by color and flashing (T14.9), plus a buzzer in AS Emergency.
- The **AMI** shows the selected mission (T14.10.4).
- The official **data logger** must be installed and fed two signal sets (T14.2).

## Is the simple "sensors to Jetson to ECUs over CAN" pipeline right?

Mostly yes, with three corrections:

1. Sensors do not all reach the Jetson the same way. LiDAR is Ethernet, the camera
   is USB/GMSL, the INS is serial. Wheel speed, steering angle, and brake pressure
   come back through the ECUs over CAN.
2. The safety path (EBS, RES e-stop, shutdown buttons, BSPD, IMD, inertia, AMS,
   SDC) is hardwired and parallel to the Jetson. It is not in the compute path and
   must keep working with the Jetson off.
3. The EBS safety logic is on its own dedicated PCB, separate from the Jetson.

## To confirm

- The real roles of the front and rear ECUs (this fixes the CAN message map).
- Electric vs combustion (affects AIRs vs fuel-pump relay wording).
- The exact LiDAR, camera, and RES models.
- Whether the SBG provides vehicle speed, or wheel speed comes from the motor
  controller over CAN, or from a separate encoder.
