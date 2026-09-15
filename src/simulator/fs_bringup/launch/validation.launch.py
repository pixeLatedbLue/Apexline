from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    generated_dir = LaunchConfiguration("generated_dir")
    use_sim_time = LaunchConfiguration("use_sim_time")
    hud_enabled = LaunchConfiguration("hud")

    monitor = Node(
        package="simulator", executable="track_monitor", name="track_monitor",
        output="screen",
        parameters=[{
            "generated_dir": generated_dir,
            "odom_topic": "/odometry/wheels",
            "frame_id": "odom",
            "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
        }],
    )

    hud = Node(
        package="simulator", executable="hud", name="hud",
        output="screen",
        condition=IfCondition(hud_enabled),
        parameters=[{"use_sim_time": ParameterValue(use_sim_time, value_type=bool)}],
    )

    return LaunchDescription([
        DeclareLaunchArgument("generated_dir", default_value=""),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        DeclareLaunchArgument("hud", default_value="true",
                              description="Show the on-screen telemetry HUD window"),
        monitor,
        hud,
    ])
