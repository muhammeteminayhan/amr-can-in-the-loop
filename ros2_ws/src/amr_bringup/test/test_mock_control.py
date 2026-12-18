"""Controller chain on mock hardware: Twist in, odometry and TF out.

Checks that the command chain (plain Twist on cmd_vel_unstamped), the controller
configuration and the TF tree work before any simulator or CAN is involved. Also checks
that the loop_probe controller records the real controller-manager loop (functional
check only; timing numbers come from M4 runs, not from this test).
"""

import os
import shutil
import tempfile
import time
import unittest

import launch_testing
import launch_testing.actions
import pytest
import rclpy
from controller_manager_msgs.srv import ListControllers, SwitchController
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from nav_msgs.msg import Odometry
from sensor_msgs.msg import JointState
from tf2_ros import Buffer, TransformListener

PROBE_CSV = os.path.join(tempfile.mkdtemp(prefix="amr_probe_"), "loop_probe.csv")


@pytest.mark.launch_test
def generate_test_description():
    control = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("amr_bringup"), "launch", "control.launch.py"])
        ),
        launch_arguments={"hw": "mock", "loop_probe_csv": PROBE_CSV}.items(),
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

    def call(self, client, request, timeout=10.0):
        self.assertTrue(client.wait_for_service(timeout_sec=timeout), client.srv_name)
        future = client.call_async(request)
        end = time.monotonic() + timeout
        while not future.done() and time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
        self.assertTrue(future.done(), f"{client.srv_name} timed out")
        return future.result()

    def test_loop_probe_records_the_controller_manager_loop(self):
        lister = self.node.create_client(ListControllers, "/controller_manager/list_controllers")
        switcher = self.node.create_client(
            SwitchController, "/controller_manager/switch_controller"
        )

        def probe_state():
            res = self.call(lister, ListControllers.Request())
            states = {c.name: c.state for c in res.controller}
            return states.get("loop_probe")

        end = time.monotonic() + 60.0
        while probe_state() != "active" and time.monotonic() < end:
            self.spin_for(0.5)
        self.assertEqual(probe_state(), "active")
        self.spin_for(2.0)

        req = SwitchController.Request()
        req.deactivate_controllers = ["loop_probe"]
        req.strictness = SwitchController.Request.STRICT
        self.assertTrue(self.call(switcher, req).ok)
        self.assertTrue(self.wait_for(lambda: os.path.exists(PROBE_CSV), 10.0), "no CSV")
        self.spin_for(0.5)  # let the file be flushed and closed

        with open(PROBE_CSV) as f:
            lines = f.read().splitlines()
        self.assertTrue(lines[0].startswith("# loop_probe"), lines[0])
        # The controller's own update_rate parameter: 0 = every controller-manager cycle.
        # The controller manager's rate (100 Hz) is checked by the mean period below.
        self.assertIn("update_rate_hz=0", lines[0])
        self.assertEqual(lines[1], "mono_ns,cm_time_ns,period_ns")
        mono = [int(line.split(",")[0]) for line in lines[2:]]
        self.assertGreater(len(mono), 150, "2 s at 100 Hz")
        self.assertEqual(mono, sorted(mono))
        mean_ms = (mono[-1] - mono[0]) / 1e6 / (len(mono) - 1)
        self.assertAlmostEqual(mean_ms, 10.0, delta=1.0)


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_cleanup(self):
        shutil.rmtree(os.path.dirname(PROBE_CSV), ignore_errors=True)

    def test_exit_codes(self, proc_info):
        # Spawners exit 0; long-running nodes are stopped by launch (SIGINT -> 0 or -2).
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
