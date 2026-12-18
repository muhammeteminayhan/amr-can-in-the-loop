"""CAN in the loop, wheels in the air: ECU sim + ros2_control with amr_can_hw.

    ecu_sim (amr_ecu_sim)  <-- SocketCAN ecu_can -->  ros2_control_node (CanSystem)

Without a fault injector both sides share one bus (host_can == ecu_can == vcan0).
With the injector (M5) the ECU sits on vcan1 and the injector bridges the two.
Needs vcan: sudo bash scripts/vcan_up.sh
"""

from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    IncludeLaunchDescription,
    OpaqueFunction,
    TimerAction,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

# Passed through to control.launch.py unchanged.
CONTROL_ARGS = {
    "heartbeat_timeout_ms": "100",
    "update_rate": "100",
    "thread_priority": "50",
    "lock_memory": "false",
    "cpu": "",
    "loop_probe_csv": "",
}


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    ecu_args = ["--can", arg("ecu_can"), "--config", arg("ecu_config"), "--quiet"]
    if arg("ecu_rt_prio") != "0":
        ecu_args += ["--rt-prio", arg("ecu_rt_prio")]
    if arg("ecu_cpu"):
        ecu_args += ["--cpu", arg("ecu_cpu")]
    if arg("ecu_trace"):
        ecu_args += ["--trace", arg("ecu_trace")]
    ecu = Node(
        package="amr_ecu_sim",
        executable="ecu_sim",
        arguments=ecu_args,
        output="screen",
    )
    control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("amr_bringup"), "launch", "control.launch.py"])
        ),
        launch_arguments={
            "hw": "can",
            "can_interface": arg("host_can"),
            **{k: arg(k) for k in CONTROL_ARGS},
        }.items(),
    )
    # The hardware is activated when the controller manager starts; give the ECU its
    # boot time (100 ms) first. Activation itself waits up to 1 s for the ECU.
    return [ecu, TimerAction(period=0.5, actions=[control])]


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument("host_can", default_value="vcan0"),
            DeclareLaunchArgument("ecu_can", default_value="vcan0"),
            DeclareLaunchArgument(
                "ecu_config",
                default_value=PathJoinSubstitution(
                    [FindPackageShare("amr_ecu_sim"), "config", "ecu_sim.yaml"]
                ),
            ),
            DeclareLaunchArgument("ecu_rt_prio", default_value="0", description="0 = SCHED_OTHER"),
            DeclareLaunchArgument("ecu_cpu", default_value=""),
            DeclareLaunchArgument("ecu_trace", default_value="", description="trace CSV path"),
            *[DeclareLaunchArgument(k, default_value=v) for k, v in CONTROL_ARGS.items()],
            OpaqueFunction(function=_setup),
        ]
    )
