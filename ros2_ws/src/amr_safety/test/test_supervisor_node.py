"""safety_supervisor as a ROS node: zero without input, passes fresh commands within
the envelope, zero when the input goes stale, zero while an e-stop is engaged."""

import time
import unittest

import launch_testing
import launch_testing.actions
import pytest
import rclpy
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch_ros.actions import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from std_msgs.msg import Bool


@pytest.mark.launch_test
def generate_test_description():
    node = Node(
        package="amr_safety",
        executable="safety_supervisor",
        parameters=[{"rate_hz": 50.0, "stale_timeout_s": 0.2}],
        output="screen",
    )
    return LaunchDescription([node, launch_testing.actions.ReadyToTest()])


class TestSupervisor(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("test_supervisor")
        cls.out = []
        cls.node.create_subscription(Twist, "cmd_vel_out", cls.out.append, 50)
        cls.cmd = cls.node.create_publisher(Twist, "cmd_vel_in", 10)
        cls.estop = cls.node.create_publisher(Bool, "estop", 10)
        latched_qos = QoSProfile(
            depth=1,
            reliability=ReliabilityPolicy.RELIABLE,
            durability=DurabilityPolicy.TRANSIENT_LOCAL,
        )
        cls.latched = cls.node.create_publisher(Bool, "estop/latched", latched_qos)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin(self, seconds, publish=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if publish is not None:
                self.cmd.publish(publish)
            rclpy.spin_once(self.node, timeout_sec=0.01)

    def last_vx(self):
        return self.out[-1].linear.x

    def test_gate(self):
        end = time.monotonic() + 30.0
        while not self.out and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.1)
        self.assertTrue(self.out, "no output from safety_supervisor")
        self.assertEqual(self.last_vx(), 0.0, "zero without input")

        fwd = Twist()
        fwd.linear.x = 0.4
        self.spin(0.5, publish=fwd)
        self.assertAlmostEqual(self.last_vx(), 0.4)

        fast = Twist()
        fast.linear.x = 3.0
        self.spin(0.3, publish=fast)
        self.assertAlmostEqual(self.last_vx(), 1.0, msg="clamped to max_linear")

        self.spin(0.5)  # input stops
        self.assertEqual(self.last_vx(), 0.0, "stale input -> zero")

        self.estop.publish(Bool(data=True))
        self.spin(0.5, publish=fwd)
        self.assertEqual(self.last_vx(), 0.0, "e-stop engaged -> zero")
        self.estop.publish(Bool(data=False))
        self.latched.publish(Bool(data=True))
        self.spin(0.5, publish=fwd)
        self.assertEqual(self.last_vx(), 0.0, "ECU latched -> zero")
        self.latched.publish(Bool(data=False))
        self.spin(0.5, publish=fwd)
        self.assertAlmostEqual(self.last_vx(), 0.4, msg="released")


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
