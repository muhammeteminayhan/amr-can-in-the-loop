"""Gazebo + navigation, headless by default, with either drive:

    ros2 launch amr_navigation sim_nav.launch.py                    # gz: ideal drive
    ros2 launch amr_navigation sim_nav.launch.py drive:=can         # CAN in the loop
    ros2 launch amr_navigation sim_nav.launch.py drive:=can loss:=0.05 seed:=3
    ros2 launch amr_navigation sim_nav.launch.py slam:=true         # build a map

drive:=gz   gz_ros2_control turns the wheels (the reference "ideal drive").
drive:=can  diff_drive_controller -> amr_can_hw/CanSystem on vcan0 -> fault_injector
            (bus model; scenario nominal, loss_1pct or loss_5pct with `seed`) -> vcan1
            -> ecu_sim_gz (firmware core + motor models, in lockstep with /clock) ->
            Gazebo wheel joints, and the joint angles back as encoder counts.
            Needs vcan: sudo bash scripts/vcan_up.sh
            Real-time knobs as in M4: controller manager SCHED_FIFO 80 on CPU 4, ECU 85
            on CPU 6, injector 84 on CPU 8 (needs an rtprio limit of 85).

The controllers file is amr_bringup's, with diff_drive_controller's odom TF switched off:
robot_localization publishes odom -> base_footprint.
"""

import os
import tempfile

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

LOSS_SCENARIOS = {"0.0": "nominal.yaml", "0.01": "loss_1pct.yaml", "0.05": "loss_5pct.yaml"}


def nav_controllers() -> str:
    """controllers.yaml with enable_odom_tf: false, as a temp file (one source of truth)."""
    src = os.path.join(get_package_share_directory("amr_bringup"), "config", "controllers.yaml")
    with open(src, encoding="utf-8") as f:
        data = yaml.safe_load(f)
    data["diff_drive_controller"]["ros__parameters"]["enable_odom_tf"] = False
    fd, path = tempfile.mkstemp(prefix="amr_nav_controllers_", suffix=".yaml")
    with os.fdopen(fd, "w", encoding="utf-8") as f:
        yaml.safe_dump(data, f)
    return path


def _include(pkg, launch_file, args):
    path = os.path.join(get_package_share_directory(pkg), "launch", launch_file)
    return IncludeLaunchDescription(
        PythonLaunchDescriptionSource(path), launch_arguments=args.items()
    )


def _can_drive(arg, controllers):
    loss = str(float(arg("loss")))
    if loss not in LOSS_SCENARIOS:
        raise RuntimeError(f"loss:={arg('loss')}: one of {sorted(LOSS_SCENARIOS)}")
    scenario = os.path.join(
        get_package_share_directory("amr_fault_injector"), "scenarios", LOSS_SCENARIOS[loss]
    )
    injector_args = ["--host", "vcan0", "--ecu", "vcan1", "--scenario", scenario]
    injector_args += ["--seed", arg("seed"), "--rt-prio", "84", "--cpu", "8"]
    if arg("injector_stats"):
        injector_args += ["--stats", arg("injector_stats")]
    ecu_config = os.path.join(get_package_share_directory("amr_ecu_sim"), "config", "ecu_sim.yaml")
    return [
        Node(
            package="amr_fault_injector",
            executable="fault_injector",
            arguments=injector_args,
            output="screen",
        ),
        Node(
            package="amr_ecu_sim",
            executable="ecu_sim_gz",
            arguments=["--can", "vcan1", "--config", ecu_config, "--rt-prio", "85", "--cpu", "6"],
            output="screen",
        ),
        _include(
            "amr_bringup",
            "control.launch.py",
            {
                "hw": "can",
                "can_interface": "vcan0",
                "controllers": controllers,
                "use_sim_time": "true",
                "update_rate": "100",
                "thread_priority": "80",
                "cpu": "4",
                # Nothing in the controller manager runs before Gazebo's first /clock.
                "enable_timeout": "60",
                # Torque last: the ECU enables only once Nav2 is up, not during its start-up.
                "enable_after": "/lifecycle_manager_localization/is_active,"
                "/lifecycle_manager_navigation/is_active",
            },
        ),
    ]


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    drive = arg("drive")
    controllers = nav_controllers()
    actions = [
        _include(
            "amr_gazebo",
            "sim_gz.launch.py",
            {
                "drive": drive,
                "headless": arg("headless"),
                "controllers": controllers,
                "x": arg("x"),
                "y": arg("y"),
                "yaw": arg("yaw"),
            },
        )
    ]
    if drive == "can":
        actions += _can_drive(arg, controllers)
    actions.append(
        _include("amr_navigation", "nav.launch.py", {"slam": arg("slam"), "map": arg("map")})
    )
    return actions


def generate_launch_description():
    share = get_package_share_directory("amr_navigation")
    return LaunchDescription(
        [
            DeclareLaunchArgument("drive", default_value="gz", choices=["gz", "can"]),
            DeclareLaunchArgument("loss", default_value="0.0", description="CAN frame loss"),
            DeclareLaunchArgument("seed", default_value="1", description="loss seed"),
            DeclareLaunchArgument("injector_stats", default_value="", description="JSON path"),
            DeclareLaunchArgument("headless", default_value="true"),
            DeclareLaunchArgument("slam", default_value="false"),
            DeclareLaunchArgument("map", default_value=os.path.join(share, "maps", "ward.yaml")),
            DeclareLaunchArgument("x", default_value="0.0"),
            DeclareLaunchArgument("y", default_value="0.0"),
            DeclareLaunchArgument("yaw", default_value="0.0"),
            OpaqueFunction(function=_setup),
        ]
    )
