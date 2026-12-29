"""drive_enable against a fake controller manager: --target inactive stops after configure,
and --wait-trigger holds inactive -> active until every Trigger service answers success
(and never enables the drive when one does not)."""

import sys
import threading
import time
from pathlib import Path

import pytest
import rclpy
from controller_manager_msgs.msg import HardwareComponentState
from controller_manager_msgs.srv import ListHardwareComponents, SetHardwareComponentState
from lifecycle_msgs.msg import State
from rclpy.executors import SingleThreadedExecutor
from std_srvs.srv import Trigger

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "scripts"))
import drive_enable  # noqa: E402

LABEL = {State.PRIMARY_STATE_INACTIVE: "inactive", State.PRIMARY_STATE_ACTIVE: "active"}


class FakeControllerManager:
    """amr_drive's lifecycle state behind the two services drive_enable uses, plus
    Trigger services whose answer the test sets."""

    def __init__(self, ns):
        self.node = rclpy.create_node("fake_cm", namespace=ns)
        self.state = "unconfigured"
        self.requests = []  # (monotonic time, target label)
        self.ready = {}
        cm = f"/{ns}/controller_manager"
        self.node.create_service(
            ListHardwareComponents, f"{cm}/list_hardware_components", self._list
        )
        self.node.create_service(
            SetHardwareComponentState, f"{cm}/set_hardware_component_state", self._set
        )
        self.executor = SingleThreadedExecutor()
        self.executor.add_node(self.node)
        self.thread = threading.Thread(target=self.executor.spin, daemon=True)
        self.thread.start()

    def add_trigger(self, name, ready):
        self.ready[name] = ready
        self.node.create_service(Trigger, name, lambda _req, res: self._trigger(name, res))

    def _trigger(self, name, res):
        res.success = self.ready[name]
        return res

    def _list(self, _req, res):
        c = HardwareComponentState(name="amr_drive")
        c.state = State(label=self.state)
        res.component = [c]
        return res

    def _set(self, req, res):
        self.requests.append((time.monotonic(), LABEL[req.target_state.id]))
        self.state = LABEL[req.target_state.id]
        res.ok = True
        return res

    def close(self):
        self.executor.shutdown()
        self.node.destroy_node()


@pytest.fixture
def ros():
    rclpy.init()
    yield
    rclpy.shutdown()


def run(ns, *extra):
    node = rclpy.create_node("drive_enable_under_test")
    try:
        args = drive_enable.parse_args(
            ["--controller-manager", f"/{ns}/controller_manager", "--retry-period", "0.1", *extra]
        )
        return drive_enable.bring_to(node, args)
    finally:
        node.destroy_node()


def test_target_inactive_only_configures(ros):
    cm = FakeControllerManager("t1")
    try:
        assert run("t1", "--target", "inactive", "--timeout", "10")
        assert cm.state == "inactive"
        assert [r[1] for r in cm.requests] == ["inactive"]
    finally:
        cm.close()


def test_enable_waits_for_every_trigger(ros):
    cm = FakeControllerManager("t2")
    cm.add_trigger("/t2/loc/is_active", True)
    cm.add_trigger("/t2/nav/is_active", False)
    cm.state = "inactive"
    became_ready = []

    def later():
        time.sleep(1.0)
        became_ready.append(time.monotonic())
        cm.ready["/t2/nav/is_active"] = True

    threading.Thread(target=later, daemon=True).start()
    try:
        ok = run(
            "t2",
            "--timeout",
            "10",
            "--wait-trigger",
            "/t2/loc/is_active",
            "--wait-trigger",
            "/t2/nav/is_active",
        )
        assert ok
        assert cm.state == "active"
        assert [r[1] for r in cm.requests] == ["active"]
        assert cm.requests[0][0] >= became_ready[0]
    finally:
        cm.close()


def test_trigger_never_ready_leaves_drive_disabled(ros):
    cm = FakeControllerManager("t3")
    cm.add_trigger("/t3/nav/is_active", False)
    try:
        ok = run("t3", "--timeout", "3", "--wait-trigger", "/t3/nav/is_active")
        assert not ok
        # Configure still happened; enable never did.
        assert cm.state == "inactive"
        assert [r[1] for r in cm.requests] == ["inactive"]
    finally:
        cm.close()
