"""Gazebo Fortress with the AMR: the reference "ideal drive" (gz_ros2_control).

ign gazebo (headless:=true -> server only, headless rendering for the LiDAR),
robot_state_publisher, spawn from /robot_description, ros_gz_bridge (/clock, /scan,
/imu), then joint_state_broadcaster -> diff_drive_controller (same controllers.yaml as
the mock and can modes). Teleop:

  ros2 run teleop_twist_keyboard teleop_twist_keyboard \\
      --ros-args -r cmd_vel:=/diff_drive_controller/cmd_vel_unstamped
"""

from launch import LaunchDescription
from launch.actions import (
    AppendEnvironmentVariable,
    DeclareLaunchArgument,
    ExecuteProcess,
    OpaqueFunction,
    RegisterEventHandler,
)
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _spawner(name):
    return Node(
        package="controller_manager",
        executable="spawner",
        arguments=[
            name,
            "--controller-manager",
            "/controller_manager",
            "--controller-manager-timeout",
            "60",
        ],
        output="screen",
    )


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    headless = arg("headless").lower() == "true"
    gz_cmd = ["ign", "gazebo", "-r", "-v", arg("gz_verbosity"), arg("world")]
    if headless:
        gz_cmd[2:2] = ["-s", "--headless-rendering"]
    gz = ExecuteProcess(cmd=gz_cmd, output="screen")

    robot_description = ParameterValue(
        Command(
            [
                "xacro ",
                PathJoinSubstitution([FindPackageShare("amr_gazebo"), "urdf", "amr_gz.urdf.xacro"]),
                " controllers:=",
                arg("controllers"),
            ]
        ),
        value_type=str,
    )
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description, "use_sim_time": True}],
        output="screen",
    )
    spawn = Node(
        package="ros_gz_sim",
        executable="create",
        arguments=[
            "-topic",
            "robot_description",
            "-name",
            "amr",
            "-x",
            arg("x"),
            "-y",
            arg("y"),
            "-z",
            "0.01",
            "-Y",
            arg("yaw"),
        ],  # fmt: skip
        output="screen",
    )
    bridge = Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[
            {
                "config_file": PathJoinSubstitution(
                    [FindPackageShare("amr_gazebo"), "config", "gz_bridge.yaml"]
                ).perform(context),
                "use_sim_time": True,
            }
        ],
        output="screen",
    )
    jsb = _spawner("joint_state_broadcaster")
    ddc = _spawner("diff_drive_controller")
    return [
        gz,
        rsp,
        bridge,
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[ddc])),
    ]


def generate_launch_description():
    share = FindPackageShare("amr_gazebo")
    return LaunchDescription(
        [
            # Fortress looks for system plugins here; the ROS env hook only sets the
            # Garden+ name (GZ_SIM_SYSTEM_PLUGIN_PATH).
            AppendEnvironmentVariable("IGN_GAZEBO_SYSTEM_PLUGIN_PATH", "/opt/ros/humble/lib"),
            DeclareLaunchArgument("headless", default_value="false"),
            DeclareLaunchArgument("gz_verbosity", default_value="2"),
            DeclareLaunchArgument(
                "world", default_value=PathJoinSubstitution([share, "worlds", "ward.sdf"])
            ),
            DeclareLaunchArgument(
                "controllers",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("amr_bringup"), "config", "controllers.yaml"]
                ),
            ),
            DeclareLaunchArgument("x", default_value="0.0"),
            DeclareLaunchArgument("y", default_value="0.0"),
            DeclareLaunchArgument("yaw", default_value="0.0"),
            OpaqueFunction(function=_setup),
        ]
    )
