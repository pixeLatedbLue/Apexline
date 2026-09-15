from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    mission = LaunchConfiguration("mission")
    return LaunchDescription([
        DeclareLaunchArgument("mission", default_value="trackdrive"),
        Node(
            package="fsd_planning", executable="planning_node", name="fsd_planning",
            output="screen",
            parameters=[{
                "mission": mission,
                "cones_topic": "/cones",
                "map_topic": "/map/cones",
                "odom_topic": "/odometry/filtered",
                "cmd_topic": "/cmd_vel",
                "wheelbase": 1.58,
                "max_speed": 8.0,
            }],
        ),
    ])
