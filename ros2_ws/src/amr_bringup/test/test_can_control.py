"""CAN in the loop, wheels in the air: diff_drive_controller -> amr_can_hw -> vcan0 ->
ECU sim (firmware core + motor model) -> encoder feedback -> odometry.

Checks the whole chain end to end: drive enable, ECU health on /diagnostics, and that
the odometry follows the commanded twist (command <-> odometry consistency). Needs
vcan0 (sudo bash scripts/vcan_up.sh); skipped without it, failed without it when
AMR_REQUIRE_VCAN=1.
"""

import os
import time
import unittest

import launch_testing
import launch_testing.actions
import pytest
import rclpy
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import Twist
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription, LogInfo, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.substitutions import FindPackageShare
from nav_msgs.msg import Odometry

IFF_UP = 0x1


def interface_up(name):
    try:
        with open(f"/sys/class/net/{name}/flags") as f:
            return int(f.read().strip(), 16) & IFF_UP != 0
    except OSError:
        return False


VCAN_UP = interface_up("vcan0")
REQUIRE_VCAN = os.environ.get("AMR_REQUIRE_VCAN") == "1"
SKIP = not VCAN_UP and not REQUIRE_VCAN


@pytest.mark.launch_test
def generate_test_description():
    if not VCAN_UP:
        # Nothing to launch, but launch must outlive the (skipped) active tests.
        idle = TimerAction(period=30.0, actions=[LogInfo(msg="vcan0 not up: nothing ran")])
        return LaunchDescription([idle, launch_testing.actions.ReadyToTest()])
    can = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution([FindPackageShare("amr_bringup"), "launch", "can.launch.py"])
        ),
    )
    return LaunchDescription([can, launch_testing.actions.ReadyToTest()])


def mean(values):
    return sum(values) / len(values)


@unittest.skipIf(SKIP, "vcan0 is not up (sudo bash scripts/vcan_up.sh)")
class TestCanControl(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        rclpy.init()
        cls.node = rclpy.create_node("test_can_control")
        cls.odom = []
        cls.diag = []
        cls.node.create_subscription(
            Odometry,
            "/diff_drive_controller/odom",
            lambda m: cls.odom.append((time.monotonic(), m)),
            50,
        )
        cls.node.create_subscription(DiagnosticArray, "/diagnostics", cls.diag.append, 10)
        cls.pub = cls.node.create_publisher(Twist, "/diff_drive_controller/cmd_vel_unstamped", 10)

    @classmethod
    def tearDownClass(cls):
        cls.node.destroy_node()
        rclpy.shutdown()

    def setUp(self):
        self.assertTrue(VCAN_UP, "vcan0 is not up and AMR_REQUIRE_VCAN=1")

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

    def ecu_status(self):
        for array in reversed(self.diag):
            for st in array.status:
                if st.name.startswith("ecu_status_broadcaster"):
                    return st
        return None

    def odom_since(self, t0):
        return [m for (t, m) in self.odom if t >= t0]

    def hold(self, cmd, seconds, settle):
        """Publish `cmd` for `seconds`; return odometry of the last `seconds - settle`."""
        start = time.monotonic()
        self.spin_for(seconds, publish=cmd)
        return self.odom_since(start + settle)

    def test_odometry_follows_the_command_through_can(self):
        enabled = self.wait_for(
            lambda: (s := self.ecu_status()) is not None and s.message == "enabled", 60.0
        )
        self.assertTrue(enabled, f"ECU not enabled: {self.ecu_status()}")
        self.assertTrue(self.wait_for(lambda: len(self.odom) > 10, 10.0), "no odometry")

        # Straight: 0.5 m/s (wheels 6.67 rad/s). The right motor is 3 % weaker in the
        # plant; the ECU's PI must hide that from the odometry.
        fwd = Twist()
        fwd.linear.x = 0.5
        steady = self.hold(fwd, 3.0, settle=1.5)
        self.assertGreater(len(steady), 50)
        vx = mean([m.twist.twist.linear.x for m in steady])
        wz = mean([m.twist.twist.angular.z for m in steady])
        self.assertAlmostEqual(vx, 0.5, delta=0.025, msg="5 % speed tracking")
        self.assertAlmostEqual(wz, 0.0, delta=0.03, msg="no yaw while driving straight")

        # Turn in place: 1.0 rad/s.
        turn = Twist()
        turn.angular.z = 1.0
        steady = self.hold(turn, 3.0, settle=1.5)
        wz = mean([m.twist.twist.angular.z for m in steady])
        vx = mean([m.twist.twist.linear.x for m in steady])
        self.assertAlmostEqual(wz, 1.0, delta=0.05)
        self.assertAlmostEqual(vx, 0.0, delta=0.02)

        # Stop.
        stopped = self.hold(Twist(), 2.0, settle=1.5)
        self.assertLess(max(abs(m.twist.twist.linear.x) for m in stopped), 0.01)
        self.assertLess(max(abs(m.twist.twist.angular.z) for m in stopped), 0.02)

        # A clean bus: no E2E errors either way.
        st = self.ecu_status()
        values = {kv.key: kv.value for kv in st.values}
        self.assertEqual(values["host_rx_e2e_errors"], "0")
        self.assertEqual(values["rx_crc_errors"], "0")
        self.assertEqual(values["rx_seq_errors"], "0")


@launch_testing.post_shutdown_test()
class TestShutdown(unittest.TestCase):
    @unittest.skipIf(not VCAN_UP, "nothing was launched")
    def test_exit_codes(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=[0, -2, -15])
