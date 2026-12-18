#!/usr/bin/env python3
"""Operator "drive enable": bring a ros2_control hardware component to active.

In can mode the drive hardware starts unconfigured (controller_manager parameter
hardware_components_initial_state), so a missing CAN interface or a silent ECU cannot
crash the controller manager at start-up, and torque is only enabled on purpose. This
tool steps the component unconfigured -> inactive -> active and retries each step
(the interface may not be up yet, the ECU may still be booting or stopping) until it
is active or the timeout expires. Exit code 0 on success.
"""

import argparse
import sys
import time

import rclpy
from controller_manager_msgs.srv import ListHardwareComponents, SetHardwareComponentState
from lifecycle_msgs.msg import State


def call(node, client, request, timeout):
    future = client.call_async(request)
    rclpy.spin_until_future_complete(node, future, timeout_sec=timeout)
    return future.result() if future.done() else None


def component_state(node, lister, name, timeout):
    res = call(node, lister, ListHardwareComponents.Request(), timeout)
    if res is None:
        return None
    for c in res.component:
        if c.name == name:
            return c.state
    return None


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--component", default="amr_drive")
    parser.add_argument("--controller-manager", default="/controller_manager")
    parser.add_argument("--timeout", type=float, default=15.0, help="seconds")
    parser.add_argument("--retry-period", type=float, default=1.0, help="seconds")
    args, _ros_args = parser.parse_known_args(argv)

    rclpy.init(args=argv)
    node = rclpy.create_node("drive_enable")
    cm = args.controller_manager.rstrip("/")
    setter = node.create_client(SetHardwareComponentState, f"{cm}/set_hardware_component_state")
    lister = node.create_client(ListHardwareComponents, f"{cm}/list_hardware_components")
    deadline = time.monotonic() + args.timeout
    ok = False
    try:
        if not (
            setter.wait_for_service(timeout_sec=args.timeout)
            and lister.wait_for_service(timeout_sec=args.timeout)
        ):
            node.get_logger().error(f"{cm} services not available")
            return 1
        steps = {
            "unconfigured": State(id=State.PRIMARY_STATE_INACTIVE, label="inactive"),
            "inactive": State(id=State.PRIMARY_STATE_ACTIVE, label="active"),
        }
        attempt = 0
        while time.monotonic() < deadline:
            state = component_state(node, lister, args.component, timeout=5.0)
            if state is None:
                # No answer yet: under use_sim_time the controller manager serves nothing
                # until /clock runs (Gazebo still loading). Not a reason to give up.
                node.get_logger().info(f"{cm} not answering yet, waiting")
                continue
            label = state.label
            if label == "active":
                node.get_logger().info(f"'{args.component}' active ({attempt} requests)")
                ok = True
                break
            target = steps.get(label)
            if target is None:
                node.get_logger().error(f"'{args.component}' is '{label}': cannot enable")
                return 1
            attempt += 1
            req = SetHardwareComponentState.Request(name=args.component, target_state=target)
            res = call(node, setter, req, timeout=5.0)
            if res is None or not res.ok:
                node.get_logger().warn(
                    f"'{args.component}' {label} -> {target.label} failed, retrying"
                )
                time.sleep(args.retry_period)
        if not ok:
            node.get_logger().error(f"'{args.component}' not active after {args.timeout:.0f} s")
    finally:
        node.destroy_node()
        rclpy.shutdown()
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
