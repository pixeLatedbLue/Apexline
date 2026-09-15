import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory("fsd_localization"), "config")
    ekf_yaml = os.path.join(cfg, "ekf.yaml")
    navsat_yaml = os.path.join(cfg, "navsat.yaml")

    use_sim_time = LaunchConfiguration("use_sim_time")
    gps_topic = LaunchConfiguration("gps_topic")
    imu_topic = LaunchConfiguration("imu_topic")

    ekf_odom = Node(
        package="robot_localization", executable="ekf_node",
        name="ekf_filter_node_odom", output="screen",
        parameters=[ekf_yaml, {"use_sim_time": use_sim_time}],
        remappings=[("odometry/filtered", "/odometry/local")],
    )
    ekf_map = Node(
        package="robot_localization", executable="ekf_node",
        name="ekf_filter_node_map", output="screen",
        parameters=[ekf_yaml, {"use_sim_time": use_sim_time}],
        remappings=[("odometry/filtered", "/odometry/filtered")],
    )
    navsat = Node(
        package="robot_localization", executable="navsat_transform_node",
        name="navsat_transform_node", output="screen",
        parameters=[navsat_yaml, {"use_sim_time": use_sim_time}],
        remappings=[
            ("imu", imu_topic),
            ("gps/fix", gps_topic),
            ("odometry/filtered", "/odometry/filtered"),
            ("odometry/gps", "/odometry/gps"),
        ],
    )
    monitor = Node(
        package="fsd_localization", executable="localization_monitor",
        name="localization_monitor", output="screen",
        parameters=[{"odom_topic": "/odometry/filtered",
                     "use_sim_time": use_sim_time}],
    )

    return LaunchDescription([
        DeclareLaunchArgument("use_sim_time", default_value="false"),
        DeclareLaunchArgument("gps_topic", default_value="/gps/fix"),
        DeclareLaunchArgument("imu_topic", default_value="/imu/data"),
        ekf_odom,
        ekf_map,
        navsat,
        monitor,
    ])
