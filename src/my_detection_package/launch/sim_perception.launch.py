from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    model = LaunchConfiguration('model_path')
    use_ekf = LaunchConfiguration('use_ekf')
    # map params shared by both SLAM implementations
    slam_params = {
        'cones_topic': '/cones',
        'odom_topic': '/odometry/wheels',
        'map_topic': '/map/cones',
        'world_frame': 'odom',
        'assoc_radius': 2.0,
        'map_max_range': 10.0,
        'min_hits': 3,
    }
    return LaunchDescription([
        DeclareLaunchArgument('model_path', default_value='best.pt'),
        DeclareLaunchArgument(
            'use_ekf', default_value='true',
            description='Use the EKF estimation layer (slam_ekf: pose correction + '
                        'map, publishes /odometry/filtered) instead of the plain '
                        'accumulating slam_node.'),
        Node(
            package='my_detection_package', executable='yolo_node', name='yolo_node',
            output='screen',
            parameters=[{
                'image_topic': '/camera/image_raw',
                'camera_info_topic': '/camera/camera_info',
                'cones_topic': '/cones',
                'model_path': model,
                'frame_id': 'base_link',
                # Geometric truth, not a round number: the camera link sits at
                # z=0.90 on `chassis`, and `chassis` sits at z=wheel_radius (0.2286)
                # above the ground, so the optical centre is 1.1286 m up. Ground
                # projection scales range DIRECTLY with this value, so a 2.5% error
                # here is a 2.5% range error at every distance.
                # FALLBACK ONLY -- extrinsics come from TF (base_link <-
                # camera_link_optical). Kept for hardware bring-up before a
                # URDF exists; yolo_node warns if these disagree with TF.
                'camera_height': 1.1286,
                'camera_x_offset': -0.37,
                'camera_pitch': 0.0,
                # best.pt classes: {0:yellow, 1:blue, 2:orange, 3:large_orange, 4:unknown}
                # (retrained model -- blue/yellow indices differ from the old one,
                # so these MUST be remapped or the boundaries swap).
                'blue_class': 1,
                'yellow_class': 0,
                # retrained model detects the sim cones well and BALANCED (no
                # yellow bias), so use a normal confidence threshold. The old
                # 0.08 noise floor + nose-box + blue-recovery hacks were only
                # needed to coax the weak model; the new model produces zero
                # nose phantoms (verified), so those are dropped -- just a small
                # min_range guards against any degenerate very-close projection.
                'conf': 0.15,           # fuller map (more distant cones) while still clean/balanced
                'nose_reject_x': 0.0,   # nose-box disabled: new model has no nose phantoms
                'nose_reject_y': 0.0,
                'min_range': 0.5,
            }],
        ),
        # EKF estimation layer: corrects the car POSE against cone landmarks and
        # publishes /odometry/filtered (drift-free) + /map/cones. Keeps the map
        # self-consistent across laps so racing stays locked to the track.
        Node(
            package='my_detection_package', executable='slam_ekf', name='slam_node',
            output='screen', condition=IfCondition(use_ekf),
            parameters=[dict(slam_params, pose_topic='/odometry/filtered')],
        ),
        # Fallback: the plain accumulating mapper (no pose correction). Relies on
        # the planner's map-freeze + distance-based lap counting to cope with drift.
        Node(
            package='my_detection_package', executable='slam_node', name='slam_node',
            output='screen', condition=UnlessCondition(use_ekf),
            parameters=[dict(slam_params, enable_loop_closure=False)],
        ),
        Node(
            package='my_detection_package', executable='display_node',
            name='display_node', output='screen',
            parameters=[{'cones_topic': '/cones'}],
        ),
    ])
