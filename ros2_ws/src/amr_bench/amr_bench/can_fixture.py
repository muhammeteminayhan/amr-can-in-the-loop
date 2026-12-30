"""Record the candump fixture of the protocol test (amr_can_protocol/test/fixtures).

One short, scripted session on vcan0 between the real host stack (ros2_control with
amr_can_hw, can.launch.py) and the ECU simulator (firmware core + motor model), with
the software e-stop node on its own socket. Wall clock, no Gazebo:

1. boot: ECU BOOT -> READY, host configures and enables the drive (MODE_REQ ENABLE);
2. drive straight at --speed m/s for --drive seconds;
3. e-stop (ESTOP_CMD active) while the command is still being sent; the ECU does a
   controlled stop (category 1) and latches ESTOP;
4. release at standstill (ESTOP_CMD reset): ECU READY;
5. the drive is enabled again (drive_enable) and held at zero;
6. the drive is disabled (hardware component inactive: MODE_REQ DISABLE, ECU READY),
   then the stack is stopped.

candump runs from before the ECU starts until after the stack has stopped. The step
times (CLOCK_REALTIME, the clock of candump's timestamps) go into the metadata file
next to the log, so the log can be read against the script.

    scripts/ws_exec.sh python3 -m amr_bench.can_fixture \\
        --out ros2_ws/src/amr_can_protocol/test/fixtures/ecu_session.log
"""

from __future__ import annotations

import argparse
import shutil
import subprocess
import sys
import time
from pathlib import Path

from amr_bench import metadata
from amr_bench.can_log import read_log
from amr_bench.run_m4 import Proc

CONFIGS = (
    "ros2_ws/src/amr_bringup/launch/can.launch.py",
    "ros2_ws/src/amr_bringup/launch/control.launch.py",
    "ros2_ws/src/amr_bringup/config/can_hardware.yaml",
    "ros2_ws/src/amr_bringup/config/controllers.yaml",
    "ros2_ws/src/amr_ecu_sim/config/ecu_sim.yaml",
    "ros2_ws/src/amr_can_protocol/dbc/amr.dbc",
)


class Session:
    """The ROS side of the script: velocity commands, e-stop, ECU state."""

    def __init__(self) -> None:
        import rclpy
        from controller_manager_msgs.srv import SetHardwareComponentState
        from geometry_msgs.msg import Twist
        from lifecycle_msgs.msg import State
        from std_msgs.msg import Bool, String
        from std_srvs.srv import Trigger

        self._rclpy = rclpy
        self._twist = Twist
        self._bool = Bool
        self._trigger = Trigger
        self._set_hw = SetHardwareComponentState
        self._state = State
        rclpy.init()
        self.node = rclpy.create_node("amr_bench_can_fixture")
        self.state = "UNKNOWN"
        self.node.create_subscription(String, "/estop/ecu_state", self._on_state, 10)
        self.cmd = self.node.create_publisher(Twist, "/diff_drive_controller/cmd_vel_unstamped", 10)
        self.estop = self.node.create_publisher(Bool, "/estop", 10)
        self.reset = self.node.create_client(Trigger, "/estop_node/reset")
        self.hw = self.node.create_client(
            SetHardwareComponentState, "/controller_manager/set_hardware_component_state"
        )
        self.events: list[tuple[str, float]] = []

    def _on_state(self, msg) -> None:
        if msg.data != self.state:
            self.events.append((f"ecu {msg.data}", time.time()))
        self.state = msg.data

    def mark(self, name: str) -> None:
        self.events.append((name, time.time()))
        print(f"{name}", flush=True)

    def spin(self, seconds: float, speed: float | None = None) -> None:
        end = time.monotonic() + seconds
        while time.monotonic() < end:
            if speed is not None:
                t = self._twist()
                t.linear.x = speed
                self.cmd.publish(t)
            self._rclpy.spin_once(self.node, timeout_sec=0.02)

    def wait_state(self, state: str, timeout: float) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end:
            self._rclpy.spin_once(self.node, timeout_sec=0.05)
            if self.state == state:
                return True
        return False

    def set_estop(self, active: bool) -> None:
        self.estop.publish(self._bool(data=active))

    def request_reset(self, timeout: float = 2.0) -> bool:
        if not self.reset.wait_for_service(timeout_sec=timeout):
            return False
        future = self.reset.call_async(self._trigger.Request())
        self._rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        return bool(future.done() and future.result().success)

    def deactivate_drive(self, timeout: float = 5.0) -> bool:
        """Hardware component active -> inactive: the host sends MODE_REQ DISABLE."""
        if not self.hw.wait_for_service(timeout_sec=timeout):
            return False
        req = self._set_hw.Request(
            name="amr_drive",
            target_state=self._state(id=self._state.PRIMARY_STATE_INACTIVE, label="inactive"),
        )
        future = self.hw.call_async(req)
        self._rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        return bool(future.done() and future.result().ok)

    def close(self) -> None:
        self.node.destroy_node()
        self._rclpy.shutdown()


def run(args: argparse.Namespace, work: Path) -> dict:
    """The scripted session. Returns the step outcomes; raises on a failed step."""
    s = Session()
    outcome: dict = {}
    try:
        if not s.wait_state("ENABLED", args.enable_timeout):
            raise RuntimeError(f"ECU not ENABLED after {args.enable_timeout} s (state {s.state})")
        s.spin(args.settle)
        s.mark("drive")
        s.spin(args.drive, speed=args.speed)
        s.mark("estop engaged")
        s.set_estop(True)
        s.spin(args.drive_into_estop, speed=args.speed)
        s.mark("command stopped")
        if not s.wait_state("ESTOP", 1.0):
            raise RuntimeError(f"ECU did not latch ESTOP (state {s.state})")
        s.spin(args.stop_wait)
        s.mark("estop disengaged, release requested")
        s.set_estop(False)
        s.spin(0.1)
        outcome["release_accepted_by_node"] = s.request_reset()
        if not s.wait_state("READY", 2.0):
            raise RuntimeError(f"ECU not READY after the release (state {s.state})")
        s.spin(args.settle)
        s.mark("enable again")
        with (work / "drive_enable.log").open("w", encoding="utf-8") as log:
            rc = subprocess.run(
                ["ros2", "run", "amr_bringup", "drive_enable", "--timeout", "10"],
                stdout=log,
                stderr=subprocess.STDOUT,
                check=False,
            ).returncode
        outcome["re_enable_rc"] = rc
        outcome["re_enabled"] = s.wait_state("ENABLED", 2.0)
        s.spin(args.settle)
        s.mark("disable")
        outcome["disabled"] = s.deactivate_drive()
        if not s.wait_state("READY", 2.0):
            raise RuntimeError(f"ECU not READY after the disable (state {s.state})")
        s.spin(args.settle)
        s.mark("stop the stack")
    finally:
        outcome["events"] = [[name, round(t, 6)] for name, t in s.events]
        s.close()
    return outcome


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--out", type=Path, required=True, help="candump -L log to write")
    ap.add_argument("--can", default="vcan0")
    ap.add_argument("--work", type=Path, default=Path("results/raw/can_fixture"))
    ap.add_argument("--repo", type=Path, default=Path("."))
    ap.add_argument("--speed", type=float, default=0.5, help="m/s")
    ap.add_argument("--drive", type=float, default=2.0, help="s before the e-stop")
    ap.add_argument("--drive-into-estop", type=float, default=0.3, help="s")
    ap.add_argument("--stop-wait", type=float, default=2.0, help="s in ESTOP before release")
    ap.add_argument("--settle", type=float, default=0.5, help="s")
    ap.add_argument("--enable-timeout", type=float, default=60.0, help="s")
    args = ap.parse_args(argv)

    if shutil.which("candump") is None:
        print("candump (can-utils) is not installed", file=sys.stderr)
        return 2
    if not Path(f"/sys/class/net/{args.can}").exists():
        print(f"{args.can} is not up (sudo bash scripts/vcan_up.sh)", file=sys.stderr)
        return 2
    work = args.work
    work.mkdir(parents=True, exist_ok=True)
    raw = work / "candump.log"

    dump = Proc(["candump", "-L", args.can], raw, merge_stderr=False)
    time.sleep(0.5)
    estop = Proc(
        [
            "ros2",
            "run",
            "amr_safety",
            "estop_node",
            "--ros-args",
            "-p",
            f"can_interface:={args.can}",
        ],
        work / "estop_node.log",
    )
    stack = Proc(
        [
            "ros2",
            "launch",
            "amr_bringup",
            "can.launch.py",
            f"host_can:={args.can}",
            f"ecu_can:={args.can}",
        ],
        work / "launch.log",
    )
    error = None
    outcome: dict = {}
    try:
        outcome = run(args, work)
    except RuntimeError as e:
        error = str(e)
    finally:
        rc_stack = stack.stop()
        rc_estop = estop.stop()
        time.sleep(0.5)
        dump.stop()
    outcome.update({"error": error, "rc_launch": rc_stack, "rc_estop_node": rc_estop})

    frames = read_log(raw)
    outcome["frames"] = len(frames)
    outcome["span_s"] = round(frames[-1].t - frames[0].t, 3) if frames else 0.0
    meta = metadata.collect(
        repo=args.repo,
        command=["python3", "-m", "amr_bench.can_fixture", *(argv or sys.argv[1:])],
        configs=[args.repo / c for c in CONFIGS],
        extra=outcome,
    )
    if error is not None:
        metadata.write(meta, work / "failed.meta.json")
        print(f"FAILED: {error} (raw files in {work})", file=sys.stderr)
        return 1
    args.out.parent.mkdir(parents=True, exist_ok=True)
    shutil.copyfile(raw, args.out)
    metadata.write(meta, args.out.with_suffix(".meta.json"))
    print(f"{args.out}: {len(frames)} frames over {outcome['span_s']} s")
    return 0


if __name__ == "__main__":
    sys.exit(main())
