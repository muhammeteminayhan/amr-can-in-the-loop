"""Gazebo (gz mode: gz_ros2_control drives the wheels) + navigation, headless by default.

    ros2 launch amr_navigation sim_nav.launch.py              # map + AMCL + Nav2
    ros2 launch amr_navigation sim_nav.launch.py slam:=true   # build a map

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


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    if arg("drive") != "gz":
        raise RuntimeError("drive:=can is not wired up yet")

    gz = os.path.join(get_package_share_directory("amr_gazebo"), "launch", "sim_gz.launch.py")
    nav = os.path.join(get_package_share_directory("amr_navigation"), "launch", "nav.launch.py")
    return [
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(gz),
            launch_arguments={
                "headless": arg("headless"),
                "controllers": nav_controllers(),
                "x": arg("x"),
                "y": arg("y"),
                "yaw": arg("yaw"),
            }.items(),
        ),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(nav),
            launch_arguments={"slam": arg("slam"), "map": arg("map")}.items(),
        ),
    ]


def generate_launch_description():
    share = get_package_share_directory("amr_navigation")
    return LaunchDescription(
        [
            DeclareLaunchArgument("drive", default_value="gz", choices=["gz", "can"]),
            DeclareLaunchArgument("loss", default_value="0.0", description="CAN frame loss"),
            DeclareLaunchArgument("seed", default_value="1", description="loss seed"),
            DeclareLaunchArgument("headless", default_value="true"),
            DeclareLaunchArgument("slam", default_value="false"),
            DeclareLaunchArgument("map", default_value=os.path.join(share, "maps", "ward.yaml")),
            DeclareLaunchArgument("x", default_value="0.0"),
            DeclareLaunchArgument("y", default_value="0.0"),
            DeclareLaunchArgument("yaw", default_value="0.0"),
            OpaqueFunction(function=_setup),
        ]
    )
