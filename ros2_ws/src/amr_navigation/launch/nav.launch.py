"""Localization (or SLAM), Nav2 and the command chain, for any drive mode.

    slam:=true   slam_toolbox mapping instead of map_server + AMCL (no speed zones)
    map:=...     map yaml (default maps/ward.yaml)

Topics (PLAN D2): controller_server -> /cmd_vel_nav -> velocity_smoother -> /nav_vel
(behavior_server publishes /nav_vel directly, as in nav2_bringup) -> twist_mux (teleop on
/teleop_vel wins) -> /cmd_vel_mux -> collision_monitor -> /cmd_vel_cm ->
safety_supervisor -> /diff_drive_controller/cmd_vel_unstamped.
robot_localization publishes odom -> base_footprint, AMCL (or slam_toolbox) map -> odom.
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.substitutions import FindPackageShare

NAV_NODES = [
    "controller_server",
    "smoother_server",
    "planner_server",
    "behavior_server",
    "bt_navigator",
    "waypoint_follower",
    "velocity_smoother",
    "collision_monitor",
]


def _setup(context):
    def arg(name):
        return LaunchConfiguration(name).perform(context)

    share = FindPackageShare("amr_navigation").perform(context)
    nav2 = f"{share}/config/nav2.yaml"
    chain = f"{share}/config/chain.yaml"
    safety = FindPackageShare("amr_safety").perform(context) + "/config/safety.yaml"
    slam = arg("slam").lower() == "true"
    sim = {"use_sim_time": arg("use_sim_time").lower() == "true"}
    out = "screen"

    def node(pkg, exe, params, name=None, remaps=()):
        return Node(
            package=pkg,
            executable=exe,
            name=name,
            parameters=[*params, sim],
            remappings=list(remaps),
            output=out,
        )

    actions = [
        node("robot_localization", "ekf_node", [f"{share}/config/ekf.yaml"], "ekf_filter_node")
    ]
    nav_nodes = list(NAV_NODES)
    if slam:
        actions.append(
            node(
                "slam_toolbox",
                "async_slam_toolbox_node",
                [f"{share}/config/slam.yaml"],
                "slam_toolbox",
            )
        )
    else:
        actions += [
            node(
                "nav2_map_server", "map_server", [nav2, {"yaml_filename": arg("map")}], "map_server"
            ),
            node("nav2_amcl", "amcl", [nav2], "amcl"),
            node(
                "nav2_lifecycle_manager",
                "lifecycle_manager",
                [{"autostart": True, "node_names": ["map_server", "amcl"]}],
                "lifecycle_manager_localization",
            ),
            node(
                "nav2_map_server",
                "map_server",
                [nav2, {"yaml_filename": arg("speed_mask")}],
                "filter_mask_server",
            ),
            node(
                "nav2_map_server",
                "costmap_filter_info_server",
                [nav2],
                "costmap_filter_info_server",
            ),
        ]
        nav_nodes += ["filter_mask_server", "costmap_filter_info_server"]

    actions += [
        node("nav2_controller", "controller_server", [nav2], remaps=[("cmd_vel", "/cmd_vel_nav")]),
        node("nav2_smoother", "smoother_server", [nav2]),
        node("nav2_planner", "planner_server", [nav2]),
        node("nav2_behaviors", "behavior_server", [nav2], remaps=[("cmd_vel", "/nav_vel")]),
        node("nav2_bt_navigator", "bt_navigator", [nav2]),
        node("nav2_waypoint_follower", "waypoint_follower", [nav2]),
        node(
            "nav2_velocity_smoother",
            "velocity_smoother",
            [nav2],
            remaps=[("cmd_vel", "/cmd_vel_nav"), ("cmd_vel_smoothed", "/nav_vel")],
        ),
        node("nav2_collision_monitor", "collision_monitor", [chain]),
        node(
            "nav2_lifecycle_manager",
            "lifecycle_manager",
            [{"autostart": True, "node_names": nav_nodes, "bond_timeout": 10.0}],
            "lifecycle_manager_navigation",
        ),
        node("twist_mux", "twist_mux", [chain], remaps=[("cmd_vel_out", "/cmd_vel_mux")]),
        node(
            "amr_safety",
            "safety_supervisor",
            [safety],
            remaps=[
                ("cmd_vel_in", "/cmd_vel_cm"),
                ("cmd_vel_out", "/diff_drive_controller/cmd_vel_unstamped"),
            ],
        ),
    ]
    return actions


def generate_launch_description():
    share = FindPackageShare("amr_navigation")
    return LaunchDescription(
        [
            DeclareLaunchArgument("slam", default_value="false"),
            DeclareLaunchArgument("use_sim_time", default_value="true"),
            DeclareLaunchArgument("map", default_value=[share, "/maps/ward.yaml"]),
            DeclareLaunchArgument("speed_mask", default_value=[share, "/maps/speed_mask.yaml"]),
            OpaqueFunction(function=_setup),
        ]
    )
