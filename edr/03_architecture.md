# TOR27_dv — finalised autonomous pipeline architecture

Week 2, item 2. Two views: the **software pipeline** as it actually runs (every box is a
real ROS 2 node, every arrow a real topic), and the **vehicle/safety architecture** the
software plugs into per FB2027 T14/T15. Mermaid source so it can be regenerated.

---

## 1. Software pipeline (ROS 2 Jazzy)

```mermaid
flowchart LR
  subgraph SENS["Sensors"]
    CAM["Camera<br/>/camera/image_raw<br/>/camera/camera_info"]
    LID["LiDAR 32-ch<br/>/scan"]
    INS["SBG Ellipse-N<br/>/imu  /gps/fix"]
    WHL["Wheel odometry<br/>/odometry/wheels"]
    TF["robot_state_publisher<br/>TF: base_link ← camera_link_optical"]
  end

  subgraph PERC["Perception  (my_detection_package)"]
    YOLO["yolo_node<br/>YOLO + TF ground projection<br/>+ cone-radius correction"]
    SLAM["slam_node<br/>landmark map, majority-vote colour,<br/>timestamped pose interpolation,<br/>drift correction, map freeze"]
    EKF["slam_ekf<br/>predict from odom,<br/>correct from landmarks"]
  end

  subgraph PLAN["Planning  (fsd_planning)"]
    PN["planning_node<br/>mission state machine<br/>centreline → corridor → min-curvature raceline<br/>grip-limited speed profile (friction ellipse)<br/>pure pursuit · lap detection · obstacle stop"]
  end

  subgraph CTRL["Control  (fsd_control)"]
    PID["control_node (PID)<br/>or mpc_control_node (LTV-MPC / OSQP)"]
    ACT["actuator_plant<br/>latency · deadband · rate limit · lag<br/>APPS/BSE interlock · torque map"]
    CAN["can_adapter<br/>/actuator/* ↔ CAN frames<br/>/as/* state in"]
  end

  subgraph AS["AS supervision"]
    GUI["control_gui / control_panel<br/>ASMS · GO · RACE · END · EBS"]
    SIG["sim_signals (sim)<br/>RES 'Go' stand-in"]
  end

  CAM --> YOLO
  TF --> YOLO
  YOLO -->|"/cones (base_link)"| SLAM
  YOLO -->|"/cones"| PN
  WHL --> SLAM
  WHL --> EKF
  INS --> EKF
  SLAM -->|"/map/cones (odom)"| PN
  SLAM --> EKF
  EKF -->|"/odometry/filtered"| PN
  WHL -->|"(sim: ground-truth pose)"| PN
  LID -->|"/scan (obstacle corridor)"| PN
  PN -->|"/planning/cmd_vel  /planning/path  /planning/status"| PID
  PID -->|"/actuator/steering_angle<br/>/actuator/throttle  /actuator/brake"| ACT
  ACT --> CAN
  GUI -->|"/as/asms_on  /as/go  /as/emergency<br/>/planning/race  /planning/end"| PN
  SIG -->|"/as/asms_on  /as/go"| PN
  CAN -->|"can0 @ 500 kbit/s"| VCU["Front ECU · Rear ECU/VCU"]

  classDef done fill:#e4f0ea,stroke:#2e6b4f,color:#141922
  classDef part fill:#f8f0df,stroke:#8a5a12,color:#141922
  classDef todo fill:#f8e9e7,stroke:#a62b22,color:#141922
  class YOLO,SLAM,PN,PID,ACT,GUI,SIG,TF done
  class EKF,CAN part
  class LID todo
```

**Legend** — green: built and measured in sim · amber: built, integration incomplete
(EKF must be on for the real car; `can_adapter` untested on hardware) · red: exists but not
functional (lidar corridor false-triggers on cones; the car is blind to obstacles).

In simulation, Gazebo Harmonic stands in for the car: `ros_gz_bridge` carries
`/cmd_vel` or `/cmd_drive` in and `/odometry/wheels`, `/camera/*`, `/scan`, `/clock` out,
and `track_monitor` scores DOO / off-course / lap time against the generated ground truth.

---

## 2. Vehicle and safety architecture (FB2027 T14 / T15)

```mermaid
flowchart TB
  subgraph ASC["Autonomous System Computer — Jetson Orin Nano"]
    SW["TOR27_dv stack<br/>(diagram 1)"]
  end

  subgraph CANBUS["CAN bus  (can0, 500 kbit/s)"]
    FE["Front ECU<br/>steering actuator · front brake<br/>reads steering angle, brake pressure"]
    RE["Rear ECU / VCU<br/>inverter torque · rear brake<br/>reads wheel speed"]
    DL["Official data logger<br/>basic + vehicle-individual signal sets (T14.2)"]
  end

  subgraph ACTU["Actuation"]
    STR["Steering actuator<br/>acts only in R2D / AS Emergency (T14.6.1)<br/>manual steering with no release step (T14.6.2)"]
    SB["Service brake actuator<br/>highest of manual/auto pressure wins (T15.1.4)"]
    EBS["EBS — passive, mechanical energy store<br/>power loss ⇒ brake (T15.2.1)<br/>≤200 ms · >10 m/s² (T15.4)"]
    DP["2× deactivation points<br/>'Brake release', red handle, no power (T15.1.8)"]
  end

  subgraph SAFE["Safety chain — hard-wired, not software"]
    ASMS["ASMS  'AS' in blue circle ≥50 mm<br/>LOTO · switches actuator power (T14.5)"]
    RES["RES vehicle module (purchased)<br/>E-stop → opens SDC · 'Go' → starts mission (T14.3)"]
    BYP["Manual-mode bypass relay<br/>NC, ASMS-supplied, forcibly-guided contact (T14.3.5)"]
    PCB["ASB functional-safety PCB<br/>self-check + continuous monitoring (T15.3.3)<br/>⇒ safe state: standstill, brakes on, SDC open"]
    SDC["Shutdown Circuit (SDC)<br/>LVMS · ASMS · TSMS · 3 buttons · BOTS · IMD<br/>inertia · BSPD · AMS · RES relay"]
  end

  subgraph HMI["Indicators"]
    ASSI["3× ASSI<br/>yellow/blue, 2–5 Hz (T14.9)"]
    BUZ["Buzzer 80–90 dBA<br/>AS Emergency (T14.9.5)"]
    AMI["AMI + mission selector<br/>no external device (T14.10)"]
  end

  SW <-->|"/actuator/* · /as/*"| FE
  SW <--> RE
  SW --> DL
  FE --> STR
  FE --> SB
  RE --> SB
  RES --> SDC
  ASMS --> SDC
  ASMS --> BYP
  BYP --> SDC
  SDC -->|"de-energised = open"| EBS
  PCB -->|"opens SDC on fault"| SDC
  PCB --> EBS
  SB -.-> DP
  EBS -.-> DP
  SW --> ASSI
  SW --> BUZ
  AMI --> SW
  ASMS -.->|"off ⇒ no AS actuation"| STR
  ASMS -.-> SB

  classDef hw fill:#e7eef7,stroke:#1b4e8c,color:#141922
  classDef safety fill:#f8e9e7,stroke:#a62b22,color:#141922
  class ASMS,RES,BYP,PCB,SDC,EBS,DP safety
  class FE,RE,DL,STR,SB,ASSI,BUZ,AMI hw
```

**The design principle the diagram encodes:** everything in the red group is hard-wired
and works with the Jetson switched off. The AS *requests* actuation over CAN; it never
holds the authority to keep the car moving. The SDC can only be closed by the AS under
the T14.4.1 conditions, and any fault the T15.3.3 PCB detects opens it, which drops EBS
power, which applies the brakes mechanically. That chain is what the judges will trace
with their finger during AS inspection, so the ASF should present it exactly this way.

---

## 3. AS state machine (T14.8, Figure 15)

```mermaid
stateDiagram-v2
  [*] --> AS_Off
  AS_Off --> AS_Ready : ASMS on · mission selected ·<br/>EBS self-check passed · brake pressure built (T14.4.1)
  AS_Ready --> AS_Driving : RES 'Go' after ≥5 s in Ready (T14.8.4)
  AS_Driving --> AS_Driving : no motion for first 3 s (T14.8.5)
  AS_Driving --> AS_Finished : mission complete
  AS_Ready --> AS_Emergency : fault / RES e-stop / SDC opens
  AS_Driving --> AS_Emergency : fault / RES e-stop / SDC opens
  AS_Emergency --> AS_Off : brake release via deactivation points (T15.1.7)
  AS_Finished --> AS_Off : ASR deactivates via RES (D2.7.1)

  note right of AS_Ready : ASSI yellow continuous
  note right of AS_Driving : ASSI yellow flashing
  note right of AS_Emergency : ASSI blue flashing + buzzer 8–10 s
  note right of AS_Finished : ASSI blue continuous
```

Implemented in `planning_node` + `sim_signals` for the sim; the real transitions are
owned by the safety PCB and `can_adapter`, with the Jetson reporting rather than
deciding AS Emergency.
