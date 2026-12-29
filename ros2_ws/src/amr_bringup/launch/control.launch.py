"""robot_state_publisher + controller_manager + controllers, without a simulator.

hw:=mock  mock_components/GenericSystem
hw:=can   amr_can_hw/CanSystem on `can_interface` (ECU and bridge started elsewhere).
          The hardware starts unconfigured. In order: drive_configure configures it
          (interfaces exist, the host sends heartbeats, the ECU stays READY with no
          command timeout armed); one spawner starts the controllers, including
          ecu_status_broadcaster (ECU health on /diagnostics); drive_enable activates it
          (the ECU enables), after every std_srvs/Trigger service in `enable_after`
          (comma-separated) answers success. Torque comes last, once the rest is up.

use_sim_time:=true (Gazebo, M6) puts robot_state_publisher, the controller manager and
its controllers on /clock, so odometry is stamped in sim time, and runs the CAN hardware's
heartbeat and link timeout on the same time (time_base:=ros): /clock reaches the nodes in
bursts after a stall, and a steady-clock heartbeat then falls behind the sim-time ECU.

Timing knobs (M4): update_rate, thread_priority (SCHED_FIFO, needs an rtprio limit),
lock_memory, cpu (taskset CPU list for the controller manager process), and
loop_probe_csv (spawns the loop_probe controller and writes its samples there).
"""

import os
import tempfile

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, RegisterEventHandler
from launch.event_handlers import OnProcessExit
from launch.substitutions import Command, LaunchConfiguration, PathJoinSubstitution
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare


def _spawner(names, extra=()):
    names = [names] if isinstance(names, str) else list(names)
    return Node(
        package="controller_manager",
        executable="spawner",
        arguments=[*names, "--controller-manager", "/controller_manager", *extra],
        output="screen",
    )


def _drive_enable(name, extra):
    return Node(
        package="amr_bringup",
        executable="drive_enable",
        name=name,
        arguments=extra,
        output="screen",
    )


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    hw = arg("hw")
    sim_time = {"use_sim_time": arg("use_sim_time").lower() == "true"}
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
                f" time_base:={'ros' if sim_time['use_sim_time'] else 'steady'}",
            ]
        ),
        value_type=str,
    )
    rsp = Node(
        package="robot_state_publisher",
        executable="robot_state_publisher",
        parameters=[{"robot_description": robot_description}, sim_time],
        output="screen",
    )
    # The overrides must be node-specific: rclcpp applies "/**" entries (what launch
    # writes for a dict) before node-specific ones, so controllers.yaml's
    # controller_manager.update_rate would beat a dict override whatever the order.
    fd, cm_overrides = tempfile.mkstemp(prefix="amr_cm_overrides_", suffix=".yaml")
    with os.fdopen(fd, "w") as f:
        f.write(
            "controller_manager:\n  ros__parameters:\n"
            f"    update_rate: {int(arg('update_rate'))}\n"
            f"    thread_priority: {int(arg('thread_priority'))}\n"
            f"    lock_memory: {'true' if arg('lock_memory').lower() == 'true' else 'false'}\n"
        )
    cpu = arg("cpu")
    # A dict is written as "/**": it reaches the controllers loaded into this process too.
    cm_params = [{"robot_description": robot_description}, sim_time, arg("controllers")]
    if hw == "can":
        cm_params.append(
            PathJoinSubstitution([FindPackageShare("amr_bringup"), "config", "can_hardware.yaml"])
        )
    cm = Node(
        package="controller_manager",
        executable="ros2_control_node",
        parameters=[*cm_params, cm_overrides],
        prefix=f"taskset -c {cpu}" if cpu else None,
        output="screen",
    )

    probe = None
    probe_csv = arg("loop_probe_csv")
    if probe_csv:
        # Parameter file next to the CSV (no stray temp files); the spawner loads it.
        os.makedirs(os.path.dirname(os.path.abspath(probe_csv)), exist_ok=True)
        param_file = os.path.abspath(probe_csv) + ".params.yaml"
        with open(param_file, "w") as f:
            f.write(f'loop_probe:\n  ros__parameters:\n    output_csv: "{probe_csv}"\n')
        probe = _spawner("loop_probe", ["--param-file", param_file])

    if hw != "can":
        jsb = _spawner("joint_state_broadcaster")
        drive = [_spawner("diff_drive_controller"), *([probe] if probe else [])]
        # Built after the list is complete: the event handler copies the action list.
        after_jsb = RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=drive))
        return [rsp, cm, jsb, after_jsb]

    # can: configure -> controllers -> (loop probe) -> enable, each step only if the one
    # before succeeded. Enabling last keeps the ECU in READY (no command timeout armed)
    # while the rest of the stack starts: under use_sim_time a start-up DDS discovery
    # burst can hold /clock back from the controller manager for ~0.3 s, and an enabled
    # ECU rightly faults on the missing commands (docs/PLAN.md, D4).
    timeout = ["--timeout", arg("enable_timeout")]
    configure = _drive_enable("drive_configure", ["--target", "inactive", *timeout])
    controllers = _spawner(
        ["joint_state_broadcaster", "diff_drive_controller", "ecu_status_broadcaster"]
    )
    waits = [w.strip() for w in arg("enable_after").split(",") if w.strip()]
    enable = _drive_enable(
        "drive_enable", [*timeout, *[a for w in waits for a in ("--wait-trigger", w)]]
    )
    chain = [configure, controllers, *([probe] if probe else []), enable]
    steps = [
        RegisterEventHandler(OnProcessExit(target_action=a, on_exit=_if_ok([b])))
        for a, b in zip(chain, chain[1:], strict=False)
    ]
    return [rsp, cm, configure, *steps]


def _if_ok(actions):
    def handler(event, _context):
        if event.returncode == 0:
            return actions
        return [LogInfo(msg=f"{event.action.name} failed: drive not enabled")]

    return handler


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
            DeclareLaunchArgument("use_sim_time", default_value="false"),
            DeclareLaunchArgument("update_rate", default_value="100"),
            DeclareLaunchArgument("thread_priority", default_value="50"),
            DeclareLaunchArgument("lock_memory", default_value="false"),
            DeclareLaunchArgument("cpu", default_value="", description="taskset CPU list"),
            DeclareLaunchArgument("loop_probe_csv", default_value=""),
            DeclareLaunchArgument("enable_timeout", default_value="15", description="s, can"),
            DeclareLaunchArgument(
                "enable_after",
                default_value="",
                description="can: std_srvs/Trigger services (comma-separated) that must answer "
                "success before the drive is enabled",
            ),
            OpaqueFunction(function=_setup),
        ]
    )
