#!/usr/bin/env python3
"""Operator "drive enable": bring a ros2_control hardware component to active.

In can mode the drive hardware starts unconfigured (controller_manager parameter
hardware_components_initial_state), so a missing CAN interface or a silent ECU cannot
crash the controller manager at start-up, and torque is only enabled on purpose. This
tool steps the component unconfigured -> inactive -> active and retries each step
(the interface may not be up yet, the ECU may still be booting or stopping) until it
reaches --target or the timeout expires. Exit code 0 on success.

--target inactive stops after configure: the interfaces exist (controllers can be
spawned), the host sends heartbeats, but the ECU is not asked to enable. --wait-trigger
SERVICE (std_srvs/Trigger, repeatable) holds the last step, inactive -> active, until
every such service answers success, e.g. Nav2's lifecycle managers' is_active: the
drive is enabled only once the rest of the stack is up, not during its start-up.
"""

import argparse
import sys
import time

import rclpy
from controller_manager_msgs.srv import ListHardwareComponents, SetHardwareComponentState
from lifecycle_msgs.msg import State
from rclpy.executors import ExternalShutdownException
from std_srvs.srv import Trigger

STEPS = {
    "unconfigured": State(id=State.PRIMARY_STATE_INACTIVE, label="inactive"),
    "inactive": State(id=State.PRIMARY_STATE_ACTIVE, label="active"),
}
RANK = {"unconfigured": 0, "inactive": 1, "active": 2}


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


def wait_triggers(node, services, deadline, poll_period=0.5):
    """True once every std_srvs/Trigger service in `services` answered success."""
    for name in services:
        client = node.create_client(Trigger, name)
        try:
            logged = False
            while time.monotonic() < deadline:
                if client.wait_for_service(timeout_sec=min(1.0, poll_period * 2)):
                    res = call(node, client, Trigger.Request(), timeout=2.0)
                    if res is not None and res.success:
                        node.get_logger().info(f"{name}: ready")
                        break
                if not logged:
                    node.get_logger().info(f"waiting for {name} before enabling the drive")
                    logged = True
                time.sleep(poll_period)
            else:
                node.get_logger().error(f"{name} not ready in time: drive not enabled")
                return False
        finally:
            node.destroy_client(client)
    return True


def bring_to(node, args):
    """Steps the component to args.target. True on success."""
    cm = args.controller_manager.rstrip("/")
    setter = node.create_client(SetHardwareComponentState, f"{cm}/set_hardware_component_state")
    lister = node.create_client(ListHardwareComponents, f"{cm}/list_hardware_components")
    deadline = time.monotonic() + args.timeout
    if not (
        setter.wait_for_service(timeout_sec=args.timeout)
        and lister.wait_for_service(timeout_sec=args.timeout)
    ):
        node.get_logger().error(f"{cm} services not available")
        return False
    pending = list(args.wait_trigger or [])
    attempt = 0
    while time.monotonic() < deadline:
        state = component_state(node, lister, args.component, timeout=5.0)
        if state is None:
            # No answer yet: under use_sim_time the controller manager serves nothing
            # until /clock runs (Gazebo still loading). Not a reason to give up.
            node.get_logger().info(f"{cm} not answering yet, waiting")
            continue
        label = state.label
        if RANK.get(label, -1) >= RANK[args.target]:
            node.get_logger().info(f"'{args.component}' {label} ({attempt} requests)")
            return True
        target = STEPS.get(label)
        if target is None:
            node.get_logger().error(f"'{args.component}' is '{label}': cannot enable")
            return False
        if target.label == "active" and pending:
            if not wait_triggers(node, pending, deadline):
                return False
            pending = []
            continue  # the state may have changed meanwhile
        attempt += 1
        req = SetHardwareComponentState.Request(name=args.component, target_state=target)
        res = call(node, setter, req, timeout=5.0)
        if res is None or not res.ok:
            node.get_logger().warn(f"'{args.component}' {label} -> {target.label} failed, retrying")
            time.sleep(args.retry_period)
    node.get_logger().error(f"'{args.component}' not {args.target} after {args.timeout:.0f} s")
    return False


def parse_args(argv):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("--component", default="amr_drive")
    parser.add_argument("--controller-manager", default="/controller_manager")
    parser.add_argument("--target", choices=["inactive", "active"], default="active")
    parser.add_argument(
        "--wait-trigger",
        action="append",
        metavar="SERVICE",
        help="std_srvs/Trigger service that must answer success before inactive -> active",
    )
    parser.add_argument("--timeout", type=float, default=15.0, help="seconds")
    parser.add_argument("--retry-period", type=float, default=1.0, help="seconds")
    args, _ros_args = parser.parse_known_args(argv)
    return args


def main(argv=None):
    args = parse_args(argv[1:] if argv else [])
    rclpy.init(args=argv)
    node = rclpy.create_node("drive_enable")
    ok = False
    try:
        ok = bring_to(node, args)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass  # launch shut down while waiting: the drive stays as it is
    finally:
        node.destroy_node()
        rclpy.try_shutdown()  # SIGINT already shuts the context down
    return 0 if ok else 1


if __name__ == "__main__":
    sys.exit(main(sys.argv))
