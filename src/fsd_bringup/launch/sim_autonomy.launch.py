"""Run the TOR27_dv autonomy stack against the Gazebo simulator.

This drives the SIMULATOR (separate `simulator`/`fs_vehicle` packages), not the
real car. Launch the sim first, then this:

    ros2 launch simulator sim.launch.py track_type:=trackdrive
    ros2 launch fsd_bringup sim_autonomy.launch.py mission:=trackdrive

Wiring (see SIM.md):
  - Pose: the sim publishes a full Gazebo odometry on /odometry/wheels, so the
    stack's odom_topic is pointed there and the EKF is NOT run (no GPS in sim).
    Do NOT run fsd_control/wheel_odometry here - it would collide on that topic.
  - Perception: the sim camera is monocular (/camera/image_raw), so the legacy
    ground-projection yolo_node is used (via my_detection_package sim_perception),
    not the depth cone_detection_node. Needs a best.pt trained on sim images.
  - Control (control:=false, default): the planner publishes /cmd_vel, which the
    sim consumes directly - good for validating perception + planning.
  - Control (control:=true, PHASE C): the planner publishes /planning/cmd_vel,
    control_node turns it into /actuator/*, and actuator_to_twist converts that
    back to /cmd_vel for the sim - so the real controller is in the loop.
  - use_sim_time:=true so the AS timers and control loop follow the Gazebo clock.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    det_share = get_package_share_directory("my_detection_package")
    bringup_share = get_package_share_directory("fsd_bringup")
    rviz_config = os.path.join(bringup_share, "rviz", "autonomy.rviz")

    mission = LaunchConfiguration("mission")
    model_path = LaunchConfiguration("model_path")
    run_perception = LaunchConfiguration("run_perception")
    launch_rviz = LaunchConfiguration("launch_rviz")
    control = LaunchConfiguration("control")
    controller = LaunchConfiguration("controller")   # pid | mpc
    metrics = LaunchConfiguration("metrics")
    obstacle_mode = LaunchConfiguration("obstacle_mode")
    auto_race = ParameterValue(LaunchConfiguration("auto_race"), value_type=bool)
    # double-typed params must be coerced from the string launch configs
    go_delay = ParameterValue(LaunchConfiguration("go_delay"), value_type=float)
    max_speed = ParameterValue(LaunchConfiguration("max_speed"), value_type=float)
    # MPC weights/rate exposed so the harness tune can be applied without editing code
    mpc_q_pos = ParameterValue(LaunchConfiguration("mpc_q_pos"), value_type=float)
    mpc_rd_steer = ParameterValue(LaunchConfiguration("mpc_rd_steer"), value_type=float)
    mpc_rate = ParameterValue(LaunchConfiguration("mpc_rate"), value_type=float)
    car_width = ParameterValue(LaunchConfiguration("car_width"), value_type=float)
    accel_max_speed = ParameterValue(LaunchConfiguration("accel_max_speed"),
                                     value_type=float)
    use_cone_dataset = ParameterValue(LaunchConfiguration("use_cone_dataset"),
                                      value_type=bool)
    safety    = ParameterValue(LaunchConfiguration("safety"),    value_type=float)
    la_min  = ParameterValue(LaunchConfiguration("lookahead_min"),  value_type=float)
    la_max  = ParameterValue(LaunchConfiguration("lookahead_max"),  value_type=float)
    la_gain = ParameterValue(LaunchConfiguration("lookahead_gain"), value_type=float)
    use_ekf = LaunchConfiguration("use_ekf")
    # With the EKF estimation layer on, the planner/controller localise against
    # the drift-corrected pose it publishes (/odometry/filtered); otherwise the
    # raw sim wheel odometry (which drifts).
    # PHASE D: with degrade_odom:=true the raw sim odometry (which is the model's
    # TRUE pose) is passed through odom_degrader first, so the stack localises on a
    # noisy, drifting estimate like the real car's. Chain:
    #   /odometry/wheels -> [degrader] -> /odometry/noisy -> [EKF] -> /odometry/filtered
    degrade_odom = LaunchConfiguration("degrade_odom")
    raw_odom = PythonExpression(
        ["'/odometry/noisy' if '", degrade_odom,
         "'.lower() in ('true','1') else '/odometry/wheels'"])
    odom = PythonExpression(
        ["'/odometry/filtered' if '", use_ekf, "'.lower() in ('true','1') else '",
         raw_odom, "'"])

    odom_degrader = Node(
        package="fsd_localization", executable="odom_degrader", name="odom_degrader",
        condition=IfCondition(degrade_odom),
        parameters=[{"in_topic": "/odometry/wheels", "out_topic": "/odometry/noisy",
                     "use_sim_time": True}],
        output="screen",
    )

    # with a controller in the loop the planner must NOT publish straight to the
    # sim's /cmd_vel; route it through control + actuator_to_twist instead.
    # NOTE: parse booleans the same way IfCondition does (case-insensitive,
    # accepts 1/true) or control:=True would launch the adapter while the
    # planner still writes /cmd_vel directly - two writers on one topic.
    planner_cmd = PythonExpression(
        ["'/planning/cmd_vel' if '", control, "'.lower() in ('true','1') else '/cmd_vel'"])
    use_pid = PythonExpression(
        ["'true' if '", control, "'.lower() in ('true','1') and '",
         controller, "'.lower() == 'pid' else 'false'"])
    # Actuator backend. Both consume the SAME /actuator/{throttle,brake,
    # steering_angle} interface the real VCU consumes, so switching between the
    # idealised sim adapter, the physical actuator plant, and (on the car) the
    # CAN adapter is a single argument -- no controller change.
    #   ideal    -> actuator_to_twist : instant, unlimited, /cmd_vel (legacy)
    #   physical -> actuator_plant    : CAN latency, deadband, rate limit, lag,
    #               APPS/BSE interlock, motor torque map -> /cmd_drive.
    #               REQUIRES the sim launched with drive_mode:=torque.
    use_ideal = PythonExpression(
        ["'true' if '", control, "'.lower() in ('true','1') and '",
         LaunchConfiguration("actuator_model"), "'.lower() == 'ideal' else 'false'"])
    use_physical = PythonExpression(
        ["'true' if '", control, "'.lower() in ('true','1') and '",
         LaunchConfiguration("actuator_model"), "'.lower() == 'physical' else 'false'"])
    use_mpc = PythonExpression(
        ["'true' if '", control, "'.lower() in ('true','1') and '",
         controller, "'.lower() == 'mpc' else 'false'"])

    perception = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(det_share, "launch", "sim_perception.launch.py")),
        launch_arguments={"model_path": model_path, "use_ekf": use_ekf}.items(),
        condition=IfCondition(run_perception),
    )

    planning = Node(
        package="fsd_planning", executable="planning_node", name="fsd_planning",
        output="screen",
        parameters=[{
            "mission": mission,
            "cones_topic": "/cones",
            "map_topic": "/map/cones",
            "odom_topic": odom,
            "cmd_topic": planner_cmd,
            "wheelbase": 1.58,
            "max_speed": max_speed,
            # pure-pursuit lookahead: L_d = clip(min + gain*v, min, max)
            # width-aware planning: the raceline stays inside
            #   measured_track_half_width - (car_width/2 + safety)
            "car_width": car_width,
            "accel_max_speed": accel_max_speed,
            "use_cone_dataset": use_cone_dataset,
            "safety": safety,
            "lookahead_min": la_min,
            "lookahead_max": la_max,
            "lookahead_gain": la_gain,
            # sim arms via sim_signals; no real CAN safety chain
            "require_safety_checks": False,
            # from a standstill only ~2 cone pairs are visible, which caps explore
            # confidence at ~0.23 (< the 0.4 default) -> the car never creeps forward
            # to map more. Lower the gate so it can bootstrap; confidence climbs to
            # ~0.75 once >=3 pairs are in view and the centerline stops falling back.
            "min_confidence": 0.2,
            # ported control features (obstacle handling + manual RACE)
            "obstacle_mode": obstacle_mode,
            "auto_race": auto_race,
            "use_sim_time": True,
        }],
    )

    # ── PHASE C: a controller + adapter in the loop (control:=true) ─────────
    # controller:=pid -> the kinematic control_node; controller:=mpc -> the MPC.
    control_node = Node(
        package="fsd_control", executable="control_node", name="fsd_control",
        output="screen", condition=IfCondition(use_pid),
        parameters=[{
            "cmd_topic": "/planning/cmd_vel",
            "odom_topic": odom,
            "state_topic": "/as/state",
            "wheelbase": 1.58,
            "use_sim_time": True,
        }],
    )
    mpc_node = Node(
        package="fsd_control", executable="mpc_control_node", name="mpc_control",
        output="screen", condition=IfCondition(use_mpc),
        parameters=[{
            "path_topic": "/planning/path",
            "odom_topic": odom,
            "state_topic": "/as/state",
            "max_speed": max_speed,
            "q_pos": mpc_q_pos,
            "rd_steer": mpc_rd_steer,
            "control_rate": mpc_rate,
            "use_sim_time": True,
        }],
    )
    adapter = Node(
        package="fsd_control", executable="actuator_to_twist", name="actuator_to_twist",
        output="screen", condition=IfCondition(use_ideal),
        parameters=[{
            "odom_topic": odom,
            "cmd_topic": "/cmd_vel",
            "wheelbase": 1.58,
            "max_speed": max_speed,
            # headroom for MPC solve-time jitter so a slow QP tick doesn't
            # false-trip the actuator staleness brake
            "actuator_timeout": 0.5,
            "use_sim_time": True,
        }],
    )

    # Physical actuator plant (synthetic actuators) -- the sim-side stand-in for
    # the real actuators, behind the same interface as can_adapter.
    actuator_plant = Node(
        package="fsd_control", executable="actuator_plant", name="actuator_plant",
        output="screen", condition=IfCondition(use_physical),
        parameters=[{"odom_topic": odom, "max_steer": 0.5, "use_sim_time": True}],
    )

    auto_arm = ParameterValue(LaunchConfiguration("auto_arm"), value_type=bool)
    sim_signals = Node(
        package="fsd_bringup", executable="sim_signals", name="sim_signals",
        output="screen",
        parameters=[{"mission": mission, "go_delay": go_delay,
                     "auto_arm": auto_arm, "use_sim_time": True}],
    )

    viz = Node(
        package="fsd_bringup", executable="viz_node", name="viz_node",
        output="screen",
        # cmd_topic = the PLANNER's command, so the HUD "target" is the true
        # target even when the adapter owns /cmd_vel in control mode
        parameters=[{"odom_topic": odom, "cmd_topic": planner_cmd,
                     "hud_frame": "base_link", "use_sim_time": True}],
    )

    # quantitative eval - tags the CSV with the controller so pid vs mpc compare
    control_metrics = Node(
        package="fsd_bringup", executable="control_metrics", name="control_metrics",
        output="screen", condition=IfCondition(metrics),
        parameters=[{"odom_topic": odom, "tag": controller, "use_sim_time": True}],
    )

    rviz = Node(
        package="rviz2", executable="rviz2", name="rviz2",
        arguments=["-d", rviz_config], output="screen",
        parameters=[{"use_sim_time": True}],
        condition=IfCondition(launch_rviz),
    )

    # on-screen pygame control dashboard (buttons + keyboard + mission tabs).
    # NOTE: control_gui is normally the TOP-LEVEL launcher -- run it standalone
    # (`ros2 run fsd_bringup control_gui`) and it owns the sim lifecycle so its
    # mission tabs can relaunch the sim on the mode's own track (see
    # sim_launcher.py). Spawning it here as a child of the stack is optional
    # (control_gui:=true) and only sensible when you do NOT switch modes from it,
    # since a mode switch tears the stack down. Hence it defaults to false.
    control_gui = Node(
        package="fsd_bringup", executable="control_gui", name="control_gui",
        output="screen", condition=IfCondition(LaunchConfiguration("control_gui")),
        parameters=[{"odom_topic": odom, "use_sim_time": True}],
    )

    return LaunchDescription([
        DeclareLaunchArgument("mission", default_value="trackdrive"),
        # MUST be absolute. A bare "best.pt" is resolved against the CWD of
        # whatever shell started the launch, so yolo_node died with
        # FileNotFoundError for anyone who launched from a different directory --
        # which took perception down with it. The weights ship in the package
        # share, so point at them there.
        DeclareLaunchArgument(
            "model_path",
            default_value=os.path.join(
                get_package_share_directory("my_detection_package"), "best.pt")),
        DeclareLaunchArgument("go_delay", default_value="3.0",
                              description="Seconds after start before the AS 'Go' is asserted"),
        DeclareLaunchArgument("run_perception", default_value="true",
                              description="Run the monocular yolo_node perception (needs best.pt)"),
        DeclareLaunchArgument("use_ekf", default_value="false",
                              description="Use the slam_ekf estimation layer (/odometry/filtered) for "
                                          "planning. Default FALSE is a SIM-ONLY convenience and must be "
                                          "flipped for anything resembling the real car: with degrade_odom "
                                          "the EKF is the difference between driving and not (MEASURED, "
                                          "seed 7: DOO 36 and 76% off-course without it, DOO 9 and 1.3% "
                                          "with it -- i.e. it restores baseline performance). It only looks "
                                          "harmful here because the sim's OdometryPublisher reports "
                                          "ground-truth pose, so there is no drift to correct and the "
                                          "cone-matching correction only injects error (measured ~1.75 m "
                                          "mean / 3.3 m peak). Set true if odometry is made drifty again."),
        DeclareLaunchArgument("max_speed", default_value="8.0"),
        DeclareLaunchArgument(
            "accel_max_speed", default_value="15.0",
            description="Speed cap for the acceleration sprint only. Higher than "
                        "max_speed (which is cornering-safe); limited by what the "
                        "vehicle stays stable at in a straight line. MEASURED on the\n"
                        "generated 78 m lane: 10/12/15 m/s all hold cross-track <=0.3 m\n"
                        "and stop by ~84 m; 18 m/s drifts 1.78 m (outside the 1.5 m\n"
                        "half-lane) and the motor tops out near 20.4 m/s anyway."),
        DeclareLaunchArgument(
            "use_cone_dataset", default_value="true",
            description="Solve the raceline from the pre-given cone dataset "
                        "(trackdrive/autocross/skidpad) instead of mapping. Set "
                        "FALSE to exercise the perception mapping path -- which is "
                        "otherwise unused on the default path and will bit-rot."),
        DeclareLaunchArgument(
            "degrade_odom", default_value="false",
            description="Inject noise + drift into odometry before the stack "
                        "sees it. The sim otherwise hands the planner the "
                        "model's TRUE pose, which the real car will not have."),
        DeclareLaunchArgument("car_width", default_value="1.6",
                              description="Physical car width in m across the widest point "
                              "(wheels included). USER-SUPPLIED - it cannot be sensed. The "
                              "raceline is kept inside measured_track_half_width - "
                              "(car_width/2 + safety)."),
        DeclareLaunchArgument("safety", default_value="0.35",
                              description="Extra lateral margin in m on top of half the car, "
                              "absorbing path-tracking error and cone/pose error. Raise if "
                              "the car clips cones on turns."),
        DeclareLaunchArgument("lookahead_min", default_value="3.2",
                              description="Pure-pursuit lookahead floor (m)"),
        DeclareLaunchArgument("lookahead_max", default_value="6.0",
                              description="Pure-pursuit lookahead ceiling (m)"),
        DeclareLaunchArgument("lookahead_gain", default_value="0.45",
                              description="Pure-pursuit lookahead gain per m/s"),
        DeclareLaunchArgument("launch_rviz", default_value="true",
                              description="Open RViz with the autonomy + HUD layout"),
        DeclareLaunchArgument("control_gui", default_value="false",
                              description="Spawn the pygame control dashboard as a child of the "
                                          "stack. Normally run it standalone instead "
                                          "(ros2 run fsd_bringup control_gui) so it owns the sim "
                                          "lifecycle and its mission tabs can relaunch per-mode tracks."),
        DeclareLaunchArgument("control", default_value="false",
                              description="PHASE C: put a controller + actuator_to_twist in the loop"),
        DeclareLaunchArgument("actuator_model", default_value="ideal",
                              description="Actuator backend when control:=true: "
                                          "'ideal' (actuator_to_twist, instant) or "
                                          "'physical' (actuator_plant: latency, rate "
                                          "limits, lag, APPS/BSE interlock, torque map "
                                          "-- needs sim drive_mode:=torque)"),
        DeclareLaunchArgument("controller", default_value="pid",
                              description="Which controller when control:=true: pid | mpc"),
        DeclareLaunchArgument("metrics", default_value="false",
                              description="Log cross-track + lap times to control_metrics_<controller>.csv"),
        DeclareLaunchArgument("obstacle_mode", default_value="manual",
                              description="Obstacle detection source: manual | lidar | both | off"),
        DeclareLaunchArgument("auto_race", default_value="false",
                              description="Auto-switch to racing after the first mapping lap. "
                                          "Default FALSE, matching the FS unknown-track events: "
                                          "the car keeps mapping lap after lap (refining the map "
                                          "each time) until the operator presses RACE on the "
                                          "control panel. Set true for unattended/headless runs."),
        DeclareLaunchArgument("auto_arm", default_value="true",
                              description="Sim auto-asserts ASMS + Go so the car drives itself; "
                                          "false = wait for the operator (control_gui ASMS/GO)"),
        DeclareLaunchArgument("mpc_q_pos", default_value="2.0",
                              description="MPC position-tracking weight (from the harness tune)"),
        DeclareLaunchArgument("mpc_rd_steer", default_value="8.0",
                              description="MPC steer-rate weight / smoothness (from the harness tune)"),
        DeclareLaunchArgument("mpc_rate", default_value="20.0",
                              description="MPC control loop rate (Hz); lower if solve can't keep up"),
        odom_degrader,
        perception,
        planning,
        control_node,
        mpc_node,
        adapter,
        actuator_plant,
        sim_signals,
        viz,
        control_metrics,
        rviz,
        control_gui,
    ])
