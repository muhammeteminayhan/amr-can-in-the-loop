"""Controller chain on mock hardware: Twist in, odometry and TF out.

Checks that the command chain (plain Twist on cmd_vel_unstamped), the controller
configuration and the TF tree work before any simulator or CAN is involved.
"""

import time
import unittest

import launch_testing
import launch_testing.actions
import pytest
import rclpy
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener


@pytest.mark.launch_test
def generate_test_description():
    control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("amr_bringup"), "launch", "control.launch.py"])
        ),
        launch_arguments={"hw": "mock"}.items(),
    )
    return LaunchDescription([control, launch_testing.actions.ReadyToTest()])


class TestMockControl(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("test_mock_control")
        cls.odom = []
        cls.joint_states = []
        cls.node.create_subscription(
            Odometry, "/diff_drive_controller/odom", lambda m: cls.odom.append(m), 10
        )
        cls.node.create_subscription(
            JointState, "/joint_states", lambda m: cls.joint_states.append(m), 10
        )
        cls.pub = cls.node.create_publisher(Twist, "/diff_drive_controller/cmd_vel_unstamped", 10)
        cls.tf_buffer = Buffer()
        cls.tf_listener = TransformListener(cls.tf_buffer, cls.node)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def spin_for(self, seconds, publish=None):
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if publish is not None:
                self.pub.publish(publish)
            rclpy.spin_once(self.node, timeout_sec=0.02)

    def wait_for(self, predicate, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def test_drive_forward_moves_odometry_and_tf(self):
        self.assertTrue(self.wait_for(lambda: len(self.odom) > 5, 60.0), "no odometry")
        self.assertTrue(self.wait_for(lambda: len(self.joint_states) > 5, 10.0), "no joints")
        names = set(self.joint_states[-1].name)
        self.assertEqual(names, {"left_wheel_joint", "right_wheel_joint"})

        x0 = self.odom[-1].pose.pose.position.x
        cmd = Twist()
        cmd.linear.x = 0.5
        self.spin_for(2.0, publish=cmd)
        self.spin_for(1.0, publish=Twist())
        dx = self.odom[-1].pose.pose.position.x - x0
        # 0.5 m/s with a 1 m/s^2 ramp for 2 s: about 0.875 m, then braking adds a bit.
        self.assertGreater(dx, 0.7)
        self.assertLess(dx, 1.2)
        self.assertAlmostEqual(self.odom[-1].pose.pose.position.y, 0.0, places=3)

        for parent, child in (
            ("odom", "base_footprint"),
            ("base_footprint", "base_link"),
            ("base_link", "laser"),
            ("base_link", "imu_link"),
            ("base_link", "left_wheel_link"),
        ):
            self.assertTrue(
                self.wait_for(
                    lambda p=parent, c=child: self.tf_buffer.can_transform(p, c, rclpy.time.Time()),
                    5.0,
                ),
                f"missing TF {parent} -> {child}",
            )


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        # Spawners exit 0; long-running nodes are stopped by launch (SIGINT -> 0 or -2).
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
