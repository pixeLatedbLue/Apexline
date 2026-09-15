import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    default_cfg = os.path.join(
        get_package_share_directory("fsd_drivers"), "config", "sbg_ellipse_n.yaml")
    config = LaunchConfiguration("config")

    return LaunchDescription([
        DeclareLaunchArgument("config", default_value=default_cfg),
        Node(
            package="sbg_driver", executable="sbg_device", name="sbg_device",
            output="screen",
            parameters=[config],
            # The SBG publishes GPS on /imu/nav_sat_fix; localization expects
            # /gps/fix. (Enable log_gps1_pos/vel in the YAML once the GNSS
            # antenna is fitted, or /gps/fix will publish nothing.)
            remappings=[("/imu/nav_sat_fix", "/gps/fix")],
        ),
    ])
