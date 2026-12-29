"""NavigateToPose client for the M6 tools (map builder, scenario runner).

Waypoint files are YAML: ``goals: [{name, x, y, yaw}, ...]`` in the map frame (m, rad).
"""

from __future__ import annotations

import math
import time
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

import yaml


@dataclass(frozen=True)
class Goal:
    name: str
    x: float
    y: float
    yaw: float


def load_goals(path: Path) -> list[Goal]:
    doc = yaml.safe_load(path.read_text(encoding="utf-8"))
    goals = [
        Goal(str(g["name"]), float(g["x"]), float(g["y"]), float(g["yaw"])) for g in doc["goals"]
    ]
    if len({g.name for g in goals}) != len(goals):
        raise ValueError(f"{path}: goal names are not unique")
    return goals


@dataclass
class NavOutcome:
    status: str  # succeeded / aborted / canceled / rejected / timeout
    sim_s: float
    wall_s: float
    recoveries: int
    feedback: list[tuple[float, float, float]] = field(default_factory=list)  # t, x, y (map)


# The command chain from where controller_server's commands enter to the drive
# controller's input: velocity_smoother -> twist_mux -> collision_monitor -> safety_supervisor.
CHAIN_IN = "/cmd_vel_nav"
CHAIN_OUT = "/diff_drive_controller/cmd_vel_unstamped"
CHAIN_PROBE_W = 0.02  # rad/s; the robot turns well under 0.02 rad before it is seen


def check_command_chain(
    node: Any, timeout_s: float, topic_in: str = CHAIN_IN, topic_out: str = CHAIN_OUT
) -> str | None:
    """Sends a small turn command into `topic_in` until it comes out of `topic_out`, then
    commands zero for 1.5 s (wall) so the chain is idle again. Catches a link that DDS
    never connected (seen in M6: safety_supervisor's subscription matched no publisher,
    so the drive got zeros for a whole run). Returns None when it passed, else what was
    missing. Wall-clock timing: the chain's own timers are mixed wall and sim time."""
    import rclpy
    from geometry_msgs.msg import Twist

    seen: list[float] = []
    pub = node.create_publisher(Twist, topic_in, 10)
    sub = node.create_subscription(Twist, topic_out, lambda m: seen.append(m.angular.z), 10)
    probe, zero = Twist(), Twist()
    probe.angular.z = CHAIN_PROBE_W

    def drive(msg: Any, until: float, stop: Any = None) -> bool:
        next_pub = 0.0
        while time.monotonic() < until:
            if time.monotonic() >= next_pub:
                pub.publish(msg)
                next_pub = time.monotonic() + 0.05
            rclpy.spin_once(node, timeout_sec=0.01)
            if stop is not None and stop():
                return True
        return False

    try:
        passed = drive(probe, time.monotonic() + timeout_s, lambda: any(w > 0.0 for w in seen))
        drive(zero, time.monotonic() + 1.5)
    finally:
        node.destroy_subscription(sub)
        node.destroy_publisher(pub)
    if passed:
        return None
    return (
        f"command chain: nothing from {topic_in} reached {topic_out} "
        f"({len(seen)} messages, none turning)"
    )


class NavClient:
    """Sends one NavigateToPose goal at a time and waits for it on the node's executor."""

    def __init__(self, node: Any) -> None:
        from nav2_msgs.action import NavigateToPose
        from rclpy.action import ActionClient

        self._node = node
        self._type = NavigateToPose
        self._client = ActionClient(node, NavigateToPose, "navigate_to_pose")

    def wait_ready(self, timeout_s: float) -> str | None:
        """Waits for sim time, the action server, an active bt_navigator (it rejects
        goals until the lifecycle manager activates it, seconds after the server
        appears) and active drive hardware (can mode enables it only after Nav2 is up).
        Returns None when ready, else what was missing."""
        import rclpy
        from lifecycle_msgs.srv import GetState

        deadline = time.monotonic() + timeout_s
        while self._sim_now() <= 0.0:
            if time.monotonic() > deadline:
                return "no /clock"
            rclpy.spin_once(self._node, timeout_sec=0.1)
        if not self._client.wait_for_server(timeout_sec=max(0.0, deadline - time.monotonic())):
            return "no navigate_to_pose action server"
        state = self._node.create_client(GetState, "/bt_navigator/get_state")
        try:
            label = "unknown"
            while time.monotonic() < deadline:
                if state.wait_for_service(timeout_sec=1.0):
                    fut = state.call_async(GetState.Request())
                    rclpy.spin_until_future_complete(self._node, fut, timeout_sec=2.0)
                    if fut.done() and fut.result() is not None:
                        label = fut.result().current_state.label
                        if label == "active":
                            return self._wait_hardware_active(deadline)
                time.sleep(0.5)
            return f"bt_navigator not active (state {label})"
        finally:
            self._node.destroy_client(state)

    def _wait_hardware_active(self, deadline: float) -> str | None:
        """Every ros2_control hardware component active (gz: the Gazebo system is from the
        start; can: drive_enable activates the CAN drive last)."""
        import rclpy
        from controller_manager_msgs.srv import ListHardwareComponents

        lister = self._node.create_client(
            ListHardwareComponents, "/controller_manager/list_hardware_components"
        )
        try:
            states = "no answer"
            while time.monotonic() < deadline:
                if lister.wait_for_service(timeout_sec=1.0):
                    fut = lister.call_async(ListHardwareComponents.Request())
                    rclpy.spin_until_future_complete(self._node, fut, timeout_sec=2.0)
                    if fut.done() and fut.result() is not None:
                        comps = fut.result().component
                        states = ", ".join(f"{c.name} {c.state.label}" for c in comps)
                        if comps and all(c.state.label == "active" for c in comps):
                            return None
                time.sleep(0.5)
            return f"drive hardware not active ({states})"
        finally:
            self._node.destroy_client(lister)

    def go(self, goal: Goal, timeout_s: float) -> NavOutcome:
        import rclpy
        from action_msgs.msg import GoalStatus

        msg = self._type.Goal()
        msg.pose.header.frame_id = "map"
        msg.pose.header.stamp = self._node.get_clock().now().to_msg()
        msg.pose.pose.position.x = goal.x
        msg.pose.pose.position.y = goal.y
        msg.pose.pose.orientation.z = math.sin(goal.yaw / 2.0)
        msg.pose.pose.orientation.w = math.cos(goal.yaw / 2.0)

        recoveries = 0
        track: list[tuple[float, float, float]] = []

        def on_feedback(fb: Any) -> None:
            nonlocal recoveries
            f = fb.feedback
            recoveries = max(recoveries, int(f.number_of_recoveries))
            p = f.current_pose.pose.position
            track.append((self._sim_now(), p.x, p.y))

        sim0, wall0 = self._sim_now(), time.monotonic()
        send = self._client.send_goal_async(msg, feedback_callback=on_feedback)
        rclpy.spin_until_future_complete(self._node, send, timeout_sec=30.0)
        handle = send.result()
        if handle is None or not handle.accepted:
            return NavOutcome("rejected", 0.0, time.monotonic() - wall0, 0)
        result = handle.get_result_async()
        rclpy.spin_until_future_complete(self._node, result, timeout_sec=timeout_s)
        if not result.done():
            cancel = handle.cancel_goal_async()
            rclpy.spin_until_future_complete(self._node, cancel, timeout_sec=10.0)
            status = "timeout"
        else:
            status = {
                GoalStatus.STATUS_SUCCEEDED: "succeeded",
                GoalStatus.STATUS_ABORTED: "aborted",
                GoalStatus.STATUS_CANCELED: "canceled",
            }.get(result.result().status, f"status {result.result().status}")
        return NavOutcome(
            status, self._sim_now() - sim0, time.monotonic() - wall0, recoveries, track
        )

    def _sim_now(self) -> float:
        return self._node.get_clock().now().nanoseconds * 1e-9
