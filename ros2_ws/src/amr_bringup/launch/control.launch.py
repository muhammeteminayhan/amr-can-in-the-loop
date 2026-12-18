"""robot_state_publisher + controller_manager + controllers, without a simulator.

hw:=mock  mock_components/GenericSystem
hw:=can   amr_can_hw/CanSystem on `can_interface` (ECU and bridge started elsewhere);
          also spawns ecu_status_broadcaster (ECU health on /diagnostics)

Timing knobs (M4): update_rate, thread_priority (SCHED_FIFO, needs an rtprio limit),
lock_memory, cpu (taskset CPU list for the controller manager process), and
loop_probe_csv (spawns the loop_probe controller and writes its samples there).
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _spawner(name, extra=()):
    return Node(
        package="controller_manager",
        executable="spawner",
        arguments=[name, "--controller-manager", "/controller_manager", *extra],
        output="screen",
    )


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    hw = arg("hw")
    xacro_file = PathJoinSubstitution(
        [FindPackageShare("amr_description"), "urdf", "amr.urdf.xacro"]
    )
    robot_description = ParameterValue(
        Command(
            [
                "xacro ",
                xacro_file,
                f" hw:={hw}",
                f" can_interface:={arg('can_interface')}",
                f" heartbeat_timeout_ms:={arg('heartbeat_timeout_ms')}",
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
    cm_overrides = {
        "update_rate": int(arg("update_rate")),
        "thread_priority": int(arg("thread_priority")),
        "lock_memory": arg("lock_memory").lower() == "true",
    }
    cpu = arg("cpu")
    cm = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[{"robot_description": robot_description}, arg("controllers"), cm_overrides],
        prefix=f"taskset -c {cpu}" if cpu else None,
        output="screen",
    )

    jsb = _spawner("joint_state_broadcaster")
    after_jsb = [_spawner("diff_drive_controller")]
    if hw == "can":
        after_jsb.append(_spawner("ecu_status_broadcaster"))
    probe_csv = arg("loop_probe_csv")
    if probe_csv:
        # Parameter file next to the CSV (no stray temp files); the spawner loads it.
        os.makedirs(os.path.dirname(os.path.abspath(probe_csv)), exist_ok=True)
        param_file = os.path.abspath(probe_csv) + ".params.yaml"
        with open(param_file, "w") as f:
            f.write(f'loop_probe:\n  ros__parameters:\n    output_csv: "{probe_csv}"\n')
        after_jsb.append(_spawner("loop_probe", ["--param-file", param_file]))
    return [
        rsp,
        cm,
        jsb,
        # Start the other controllers after the joint state broadcaster is up.
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=after_jsb)),
    ]


def generate_launch_description():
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
            DeclareLaunchArgument("update_rate", default_value="100"),
            DeclareLaunchArgument("thread_priority", default_value="50"),
            DeclareLaunchArgument("lock_memory", default_value="false"),
            DeclareLaunchArgument("cpu", default_value="", description="taskset CPU list"),
            DeclareLaunchArgument("loop_probe_csv", default_value=""),
            OpaqueFunction(function=_setup),
        ]
    )
