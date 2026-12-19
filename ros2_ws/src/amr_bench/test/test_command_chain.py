import pytest

rclpy = pytest.importorskip("rclpy")
from geometry_msgs.msg import Twist  # noqa: E402

from amr_bench.nav_client import check_command_chain  # noqa: E402


@pytest.fixture
def node():
    rclpy.init()
    n = rclpy.create_node("test_command_chain")
    yield n
    n.destroy_node()
    rclpy.shutdown()


def test_a_chain_that_passes_commands_is_ready(node):
    out = node.create_publisher(Twist, "/test_chain_a/out", 10)
    node.create_subscription(Twist, "/test_chain_a/in", out.publish, 10)
    assert check_command_chain(node, 5.0, "/test_chain_a/in", "/test_chain_a/out") is None


def test_a_chain_that_only_sends_zeros_is_not_ready(node):
    # The M6 failure: safety_supervisor kept publishing zeros, its input never connected.
    out = node.create_publisher(Twist, "/test_chain_b/out", 10)
    node.create_timer(0.02, lambda: out.publish(Twist()))
    err = check_command_chain(node, 1.0, "/test_chain_b/in", "/test_chain_b/out")
    assert err is not None
    assert "none turning" in err
