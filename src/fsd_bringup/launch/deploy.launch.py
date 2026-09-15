"""Full on-car autonomy bring-up for the Jetson.

Pipeline:
  camera_node (RealSense)  -> /camera/color_image, /camera/depth_image, /camera/color_info
    -> fsd_localization  (EKF: IMU + GPS + wheel speed  -> /odometry/filtered)
    -> perception        (cone_detection -> /cones, slam -> /map/cones)
    -> fsd_planning      (planner + AS state machine -> /cmd_vel)
    -> fsd_control       (speed PID + steering -> /actuator/* -> CAN -> VCU)

This launches the camera, the ros2_socketcan bridge (via control.launch.py) and
the static TF tree. Start the IMU/GPS driver with sensors:=true (or separately)
so /imu/data and /gps/fix exist. See README.md.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.descriptions import ParameterValue


def generate_launch_description():
    loc_share = get_package_share_directory("fsd_localization")
    ctrl_share = get_package_share_directory("fsd_control")
    drivers_share = get_package_share_directory("fsd_drivers")

    mission = LaunchConfiguration("mission")
    model_path = LaunchConfiguration("model_path")
    use_can = LaunchConfiguration("use_can")
    sensors = LaunchConfiguration("sensors")
    # Camera mount in base_link metres/radians. TODO: measure on the car and
    # keep these consistent with the base_link->camera_link static transform.
    cam_x = LaunchConfiguration("camera_x_offset")
    cam_y = LaunchConfiguration("camera_y_offset")
    cam_z = LaunchConfiguration("camera_z_offset")
    cam_pitch = LaunchConfiguration("camera_pitch")
    odom = "/odometry/filtered"

    # ---- Static TF tree (sensor frames -> base_link). Placeholder values:
    # measure the real mounting offsets/orientations on the assembled car. ----
    def stf(name, args):
        return Node(package="tf2_ros", executable="static_transform_publisher",
                    name=name, output="screen", arguments=args)

    tf_imu = stf("tf_base_imu", [
        "--x", "0", "--y", "0", "--z", "0",
        "--roll", "0", "--pitch", "0", "--yaw", "0",
        "--frame-id", "base_link", "--child-frame-id", "imu_link"])
    tf_cam = stf("tf_base_camera", [
        "--x", cam_x, "--y", cam_y, "--z", cam_z,
        "--roll", "0", "--pitch", cam_pitch, "--yaw", "0",
        "--frame-id", "base_link", "--child-frame-id", "camera_link"])
    # camera_link (body axes) -> camera_optical_frame (REP-103 optical rotation)
    tf_cam_opt = stf("tf_camera_optical", [
        "--x", "0", "--y", "0", "--z", "0",
        "--roll", "-1.5708", "--pitch", "0", "--yaw", "-1.5708",
        "--frame-id", "camera_link", "--child-frame-id", "camera_optical_frame"])
    tf_gps = stf("tf_base_gps", [
        "--x", "0", "--y", "0", "--z", "0",
        "--roll", "0", "--pitch", "0", "--yaw", "0",
        "--frame-id", "base_link", "--child-frame-id", "gps"])

    sensor_drivers = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(drivers_share, "launch", "sensors.launch.py")),
        condition=IfCondition(sensors))

    localization = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(loc_share, "launch", "localization.launch.py")))

    # Perception (Intel RealSense, depth based): camera publishes color + depth +
    # info; cone_detection_node runs YOLO on the colour image, reads the depth at
    # each box for a 3D position, then applies the camera->base_link extrinsic
    # (camera_*_offset / camera_pitch) so cones are in the vehicle frame.
    camera = Node(
        package="my_detection_package", executable="camera_node", name="camera_node",
        output="screen",
        parameters=[{"frame_id": "camera_optical_frame"}],
    )
    cone_det = Node(
        package="my_detection_package", executable="cone_detection_node",
        name="cone_detection_node", output="screen",
        parameters=[{
            "image_topic": "/camera/color_image",
            "depth_topic": "/camera/depth_image",
            "camera_info_topic": "/camera/color_info",
            "cones_topic": "/cones",
            "model_path": model_path,
            "frame_id": "base_link",
            "blue_class": 0,
            "yellow_class": 1,
            # launch substitutions resolve to STRINGS; the node declares these as
            # doubles, so coerce or the node dies at startup with a type error
            "camera_x_offset": ParameterValue(cam_x, value_type=float),
            "camera_y_offset": ParameterValue(cam_y, value_type=float),
            "camera_z_offset": ParameterValue(cam_z, value_type=float),
            "camera_pitch": ParameterValue(cam_pitch, value_type=float),
        }],
    )
    slam = Node(
        package="my_detection_package", executable="slam_node", name="slam_node",
        output="screen",
        parameters=[{
            "cones_topic": "/cones",
            "odom_topic": odom,
            "map_topic": "/map/cones",
            "world_frame": "map",
        }],
    )

    planning = Node(
        package="fsd_planning", executable="planning_node", name="fsd_planning",
        output="screen",
        parameters=[{
            "mission": mission,
            "cones_topic": "/cones",
            "map_topic": "/map/cones",
            "odom_topic": odom,
            "cmd_topic": "/cmd_vel",
            "wheelbase": 1.58,
            "max_speed": 8.0,
        }],
    )

    control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ctrl_share, "launch", "control.launch.py")),
        launch_arguments={"odom_topic": odom, "use_can": use_can}.items(),
    )

    return LaunchDescription([
        DeclareLaunchArgument("mission", default_value="trackdrive"),
        DeclareLaunchArgument("model_path", default_value="best.pt"),
        DeclareLaunchArgument("use_can", default_value="true"),
        DeclareLaunchArgument("sensors", default_value="false",
                              description="Also launch on-car sensor drivers (SBG IMU)"),
        DeclareLaunchArgument("camera_x_offset", default_value="0.0",
                              description="Camera forward offset from base_link (m). TODO: measure."),
        DeclareLaunchArgument("camera_y_offset", default_value="0.0",
                              description="Camera left offset from base_link (m). TODO: measure."),
        DeclareLaunchArgument("camera_z_offset", default_value="0.0",
                              description="Camera height above base_link (m). TODO: measure."),
        DeclareLaunchArgument("camera_pitch", default_value="0.0",
                              description="Camera downward pitch (rad). TODO: measure."),
        tf_imu,
        tf_cam,
        tf_cam_opt,
        tf_gps,
        sensor_drivers,
        localization,
        camera,
        cone_det,
        slam,
        planning,
        control,
    ])
