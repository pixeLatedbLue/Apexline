"""Record an auto-labeled YOLO dataset from the running simulator.

Run the sim with the camera ON, drive the car around (planner or manual), and
this captures image+label pairs. Match render_mode to what the model will see at
inference (e.g. high meshes vs performance cylinders).

    ros2 launch simulator sim.launch.py track_type:=trackdrive enable_camera:=true render_mode:=high
    ros2 launch simulator autolabel.launch.py dataset_dir:=~/fs_yolo_dataset
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    dataset_dir = LaunchConfiguration("dataset_dir")
    capture_every = LaunchConfiguration("capture_every")
    use_sim_time = LaunchConfiguration("use_sim_time")

    return LaunchDescription([
        DeclareLaunchArgument("dataset_dir", default_value="~/fs_yolo_dataset"),
        DeclareLaunchArgument("capture_every", default_value="5"),
        DeclareLaunchArgument("use_sim_time", default_value="true"),
        Node(
            package="simulator", executable="auto_labeler", name="auto_labeler",
            output="screen",
            parameters=[{
                "dataset_dir": dataset_dir,
                "capture_every": ParameterValue(capture_every, value_type=int),
                "image_topic": "/camera/image_raw",
                "camera_info_topic": "/camera/camera_info",
                "odom_topic": "/odometry/wheels",
                "camera_x_offset": -0.37,
                "camera_height": 1.10,
                "camera_pitch": 0.0,
                "use_sim_time": ParameterValue(use_sim_time, value_type=bool),
            }],
        ),
    ])
