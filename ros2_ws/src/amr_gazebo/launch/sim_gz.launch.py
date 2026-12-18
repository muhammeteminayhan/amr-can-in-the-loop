"""Gazebo Fortress with the AMR.

drive:=gz (default): the reference "ideal drive" (gz_ros2_control), as below.
drive:=can: the wheels are driven by the ECU simulator (amr_ecu_sim/ecu_sim_gz) through
ros_gz_bridge (gz_bridge_can.yaml); no ros2_control, robot_state_publisher or spawners
here: amr_bringup's control.launch.py (hw:=can) brings those up with the CAN hardware.

ign gazebo (headless:=true -> server only, headless rendering for the LiDAR),
robot_state_publisher, spawn from /robot_description, ros_gz_bridge (/clock, /scan,
/imu), then joint_state_broadcaster -> diff_drive_controller (same controllers.yaml as
the mock and can modes). Teleop:

  ros2 run teleop_twist_keyboard teleop_twist_keyboard \\
      --ros-args -r cmd_vel:=/diff_drive_controller/cmd_vel_unstamped
"""

import os
import tempfile

import yaml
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


def _bridge(context, configs):
    """ros_gz_bridge with the entries of several config files (one parameter file)."""
    share = FindPackageShare("amr_gazebo").perform(context)
    entries = []
    for c in configs:
        path = c if os.path.isabs(c) else os.path.join(share, "config", c)
        with open(path, encoding="utf-8") as f:
            entries += yaml.safe_load(f)
    if len(configs) == 1:
        config_file = configs[0]
    else:
        fd, config_file = tempfile.mkstemp(prefix="amr_gz_bridge_", suffix=".yaml")
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            yaml.safe_dump(entries, f)
    return Node(
        package="ros_gz_bridge",
        executable="parameter_bridge",
        parameters=[{"config_file": config_file, "use_sim_time": True}],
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

    xacro_file = PathJoinSubstitution([FindPackageShare("amr_gazebo"), "urdf", "amr_gz.urdf.xacro"])
    bridge_config = PathJoinSubstitution(
        [FindPackageShare("amr_gazebo"), "config", "gz_bridge.yaml"]
    ).perform(context)
    pose = ["-x", arg("x"), "-y", arg("y"), "-z", "0.01", "-Y", arg("yaw")]

    if arg("drive") == "can":
        description = Command(["xacro ", xacro_file, " drive:=can"]).perform(context)
        fd, urdf_path = tempfile.mkstemp(prefix="amr_gz_can_", suffix=".urdf")
        with os.fdopen(fd, "w", encoding="utf-8") as f:
            f.write(description)
        spawn = Node(
            package="ros_gz_sim",
            executable="create",
            arguments=["-file", urdf_path, "-name", "amr", *pose],
            output="screen",
        )
        return [gz, _bridge(context, [bridge_config, "gz_bridge_can.yaml"]), spawn]

    robot_description = ParameterValue(
        Command(["xacro ", xacro_file, " controllers:=", arg("controllers")]),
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
        arguments=["-topic", "robot_description", "-name", "amr", *pose],
        output="screen",
    )
    bridge = _bridge(context, [bridge_config])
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
            DeclareLaunchArgument("drive", default_value="gz", choices=["gz", "can"]),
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
