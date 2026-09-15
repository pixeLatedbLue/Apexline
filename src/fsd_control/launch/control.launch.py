from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, EmitEvent, RegisterEventHandler
from launch.conditions import IfCondition
from launch.events import matches_action
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, LifecycleNode
from launch_ros.event_handlers import OnStateTransition
from launch_ros.events.lifecycle import ChangeState
from lifecycle_msgs.msg import Transition


def generate_launch_description():
    odom_topic = LaunchConfiguration("odom_topic")
    use_can = LaunchConfiguration("use_can")
    can_interface = LaunchConfiguration("can_interface")

    # ros2_socketcan bridges /to_can_bus and /from_can_bus to the real bus.
    # These are LIFECYCLE nodes: they must be configured then activated or they
    # never bridge a frame. We emit configure on start and activate once each
    # reaches the 'inactive' state. The can0 interface must be up first:
    #   sudo ip link set can0 up type can bitrate 500000
    def lifecycle_can(name, executable):
        node = LifecycleNode(
            package="ros2_socketcan", executable=executable, name=name,
            namespace="", output="screen", condition=IfCondition(use_can),
            parameters=[{"interface": can_interface}],
        )
        configure = EmitEvent(
            event=ChangeState(lifecycle_node_matcher=matches_action(node),
                              transition_id=Transition.TRANSITION_CONFIGURE),
            condition=IfCondition(use_can))
        activate = RegisterEventHandler(
            OnStateTransition(
                target_lifecycle_node=node, goal_state="inactive",
                entities=[EmitEvent(event=ChangeState(
                    lifecycle_node_matcher=matches_action(node),
                    transition_id=Transition.TRANSITION_ACTIVATE))]),
            condition=IfCondition(use_can))
        return node, configure, activate

    recv, recv_cfg, recv_act = lifecycle_can(
        "socket_can_receiver", "socket_can_receiver_node_exe")
    send, send_cfg, send_act = lifecycle_can(
        "socket_can_sender", "socket_can_sender_node_exe")

    control = Node(
        package="fsd_control", executable="control_node", name="fsd_control",
        output="screen",
        parameters=[{
            "cmd_topic": "/cmd_vel",
            "odom_topic": odom_topic,
            "state_topic": "/as/state",
            "wheelbase": 1.58,
        }],
    )
    wheel_odom = Node(
        package="fsd_control", executable="wheel_odometry", name="wheel_odometry",
        output="screen",
        parameters=[{"speed_topic": "/vehicle/speed", "odom_topic": "/odometry/wheels"}],
    )
    can = Node(
        package="fsd_control", executable="can_adapter", name="can_adapter",
        output="screen", condition=IfCondition(use_can),
    )

    return LaunchDescription([
        DeclareLaunchArgument("odom_topic", default_value="/odometry/filtered"),
        DeclareLaunchArgument("use_can", default_value="true",
                              description="Run the CAN adapter + ros2_socketcan bridge"),
        DeclareLaunchArgument("can_interface", default_value="can0"),
        recv, recv_act, recv_cfg,
        send, send_act, send_cfg,
        control,
        wheel_odom,
        can,
    ])
