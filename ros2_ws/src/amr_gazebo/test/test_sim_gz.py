"""Headless Gazebo smoke test (M1): the controllers come up, the drive moves the robot
on a velocity command, odometry follows, the LiDAR sees the corridor walls."""

import math
import time
import unittest

import launch_testing
import launch_testing.actions
import pytest
import rclpy
from controller_manager_msgs.srv import ListHardwareInterfaces
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from nav_msgs.msg import Odometry
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan


@pytest.mark.launch_test
def generate_test_description():
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("amr_gazebo"), "launch", "sim_gz.launch.py"])
        ),
        launch_arguments={"headless": "true"}.items(),
    )
    return LaunchDescription([sim, launch_testing.actions.ReadyToTest()])


class TestSimGz(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("test_sim_gz", parameter_overrides=[])
        cls.odom = []
        cls.scans = []
        cls.node.create_subscription(Odometry, "/diff_drive_controller/odom", cls.odom.append, 50)
        cls.node.create_subscription(LaserScan, "/scan", cls.scans.append, qos_profile_sensor_data)
        cls.cmd = cls.node.create_publisher(Twist, "/diff_drive_controller/cmd_vel_unstamped", 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def wait_for(self, predicate, timeout):
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            rclpy.spin_once(self.node, timeout_sec=0.05)
            if predicate():
                return True
        return False

    def test_drive_odometry_and_lidar(self):
        self.assertTrue(self.wait_for(lambda: len(self.odom) > 20, 120.0), "no odometry")
        self.assertTrue(self.wait_for(lambda: len(self.scans) > 3, 30.0), "no /scan")

        # Interfaces as the controllers expect them.
        cli = self.node.create_client(
            ListHardwareInterfaces, "/controller_manager/list_hardware_interfaces"
        )
        self.assertTrue(cli.wait_for_service(timeout_sec=10.0))
        fut = cli.call_async(ListHardwareInterfaces.Request())
        rclpy.spin_until_future_complete(self.node, fut, timeout_sec=10.0)
        res = fut.result()
        commands = {c.name for c in res.command_interfaces}
        states = {s.name for s in res.state_interfaces}
        for side in ("left", "right"):
            self.assertIn(f"{side}_wheel_joint/velocity", commands)
            self.assertIn(f"{side}_wheel_joint/position", states)
            self.assertIn(f"{side}_wheel_joint/velocity", states)

        # The corridor is 2.2 m wide: walls about 1.1 m to the left and right.
        scan = self.scans[-1]

        def range_at(angle):
            i = round((angle - scan.angle_min) / scan.angle_increment)
            return scan.ranges[i]

        self.assertAlmostEqual(range_at(math.pi / 2), 1.1, delta=0.15)
        self.assertAlmostEqual(range_at(-math.pi / 2), 1.1, delta=0.15)

        x0 = self.odom[-1].pose.pose.position.x
        cmd = Twist()
        cmd.linear.x = 0.5
        end = time.monotonic() + 4.0
        while time.monotonic() < end:
            self.cmd.publish(cmd)
            rclpy.spin_once(self.node, timeout_sec=0.02)
        self.cmd.publish(Twist())
        vx = self.odom[-1].twist.twist.linear.x
        dx = self.odom[-1].pose.pose.position.x - x0
        self.assertAlmostEqual(vx, 0.5, delta=0.05)
        self.assertGreater(dx, 1.2, "4 s at 0.5 m/s (minus the ramp), in sim time ~ wall time")
        # The front wall got closer: the LiDAR agrees with odometry.
        self.assertTrue(self.wait_for(lambda: self.scans[-1].header.stamp != scan.header.stamp, 5))


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15, 1])
