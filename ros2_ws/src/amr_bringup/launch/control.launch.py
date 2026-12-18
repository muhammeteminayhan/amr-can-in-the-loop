"""robot_state_publisher + controller_manager + controllers, without a simulator.

hw:=mock  mock_components/GenericSystem
hw:=can   amr_can_hw/CanSystem on `can_interface` (ECU and bridge started elsewhere)
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def generate_launch_description():
    hw = LaunchConfiguration("hw")
    can_interface = LaunchConfiguration("can_interface")
    controllers = LaunchConfiguration("controllers")
    hb_timeout = LaunchConfiguration("heartbeat_timeout_ms")

    xacro_file = PathJoinSubstitution(
        [FindPackageShare("amr_description"), "urdf", "amr.urdf.xacro"]
    )
    robot_description = ParameterValue(
        Command(
            [
                "xacro ",
                xacro_file,
                " hw:=",
                hw,
                " can_interface:=",
                can_interface,
                " heartbeat_timeout_ms:=",
                hb_timeout,
            ]
        ),
        value_type=str,
    )

    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}],
        output="screen",
    )
    cm = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[{"robot_description": robot_description}, controllers],
        output="screen",
    )
    jsb = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["joint_state_broadcaster", "--controller-manager", "/controller_manager"],
        output="screen",
    )
    ddc = Node(
        package="controller_manager",
        executable="spawner",
        arguments=["diff_drive_controller", "--controller-manager", "/controller_manager"],
        output="screen",
    )
    return LaunchDescription(
        [
            DeclareLaunchArgument("hw", default_value="mock", choices=["mock", "can"]),
            DeclareLaunchArgument("can_interface", default_value="vcan0"),
            DeclareLaunchArgument("heartbeat_timeout_ms", default_value="100"),
            DeclareLaunchArgument(
                "controllers",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("amr_bringup"), "config", "controllers.yaml"]
                ),
            ),
            rsp,
            cm,
            jsb,
            # Start the drive controller after the broadcaster is up.
            RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[ddc])),
        ]
    )
