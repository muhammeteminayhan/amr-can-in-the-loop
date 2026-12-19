"""M6 scenario runner: Nav2 through a goal list, N independent runs per condition.

    python3 -m amr_bench.nav_scenario --drive gz --runs 5 --out results/raw/m6/gz
    python3 -m amr_bench.nav_scenario --drive can --loss 0.05 --out results/raw/m6/can5
    python3 -m amr_bench.nav_scenario --goals tuning ...   # the only goals used for tuning

Each run starts a fresh simulation (robot at the origin), drives the legs in order and
records ground truth, /clock against the wall clock (real-time factor), header stamps
against /clock and every node's use_sim_time. A test-goal file must match its .lock
hash (locked before tuning). Writes run<k>.json (+ run<k>_track.csv, launch logs)
into --out; nav_report.py turns the condition folders into the results table.
"""

from __future__ import annotations

import argparse
import csv
import datetime as dt
import json
import math
import re
import statistics
import sys
import time
from pathlib import Path
from typing import Any

from amr_bench import metadata
from amr_bench.nav_client import Goal, NavClient, check_command_chain, load_goals
from amr_bench.nav_metrics import leg_metrics, rtf
from amr_bench.run_m4 import Proc
from amr_bench.world_geom import load_boxes

HERE = Path(__file__).resolve().parent.parent
GOAL_SETS = {
    "test": HERE / "config" / "nav_goals_test.yaml",
    "tuning": HERE / "config" / "nav_goals_tuning.yaml",
}
# Topics whose header stamps must be on the /clock time base.
STAMPED = {
    "/scan": "sensor_msgs/msg/LaserScan",
    "/imu": "sensor_msgs/msg/Imu",
    "/diff_drive_controller/odom": "nav_msgs/msg/Odometry",
    "/odometry/filtered": "nav_msgs/msg/Odometry",
    "/ground_truth/odom": "nav_msgs/msg/Odometry",
}
# Nodes whose use_sim_time is expected to be false or unanswered, and why.
NODE_NOTES = {
    "ecu_sim_gz": "reads /clock itself: the ECU loop is in lockstep with Gazebo",
    "gz_ros2_control": "plugin-internal node: fetches robot_description, publishes nothing",
    "bt_navigator_navigate_to_pose_rclcpp_node": "BT helper node, spun only while a BT runs",
    "bt_navigator_navigate_through_poses_rclcpp_node": "BT helper node, spun only while a BT runs",
    "amr_clock_probe": "the /clock delivery probe measures against the wall clock",
}
# Same, by name prefix.
NODE_NOTE_PREFIXES = {
    "spawner_": "controller_manager's spawner CLI, alive only until its controller is active",
}


CHAIN_TIMEOUT_S = 30.0  # wall; see nav_client.check_command_chain


class LockError(RuntimeError):
    pass


def verify_lock(goals: Path) -> str | None:
    """SHA-256 of the goal file; raises if a .lock next to it names another hash."""
    digest = metadata.file_sha256(goals)
    lock = goals.with_suffix(".lock")
    if not lock.exists():
        return None
    locked = lock.read_text(encoding="utf-8").split()[0]
    if locked != digest:
        raise LockError(f"{goals.name} changed since it was locked ({lock.name}): refusing")
    return digest


def launch_cmd(args: argparse.Namespace, seed: int, injector_stats: Path) -> list[str]:
    cmd = ["ros2", "launch", "amr_navigation", "sim_nav.launch.py", f"drive:={args.drive}"]
    if args.drive == "can":
        cmd += [f"loss:={args.loss}", f"seed:={seed}", f"injector_stats:={injector_stats}"]
    return cmd


def ecu_summaries(log: Path) -> list[str]:
    """The ECU simulator's and injector's own end-of-run lines (can drive)."""
    if not log.exists():
        return []
    keep = ("ecu_sim_gz: steps=", "ecu_sim_gz: joint states", "ecu_sim_gz: t=")
    return [
        line.split("] ", 1)[-1].strip()[:300]
        for line in log.read_text(encoding="utf-8", errors="replace").splitlines()
        if any(k in line for k in keep)
    ]


def yaw_of(q: Any) -> float:
    return math.atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z))


class Recorder:
    """Subscriptions of one run; all callbacks run on the runner node's executor."""

    def __init__(self, node: Any) -> None:
        from geometry_msgs.msg import Twist
        from nav2_msgs.msg import SpeedLimit
        from nav_msgs.msg import Odometry
        from rclpy.qos import qos_profile_sensor_data
        from rosgraph_msgs.msg import Clock
        from rosidl_runtime_py.utilities import get_message

        self.node = node
        self.poses: list[tuple[float, float, float, float]] = []
        self.clock: list[tuple[float, float]] = []
        self.sim_now = 0.0
        self.ages: dict[str, list[float]] = {t: [] for t in STAMPED}
        self.cm: list[tuple[float, float, float]] = []
        self.speed_limits: list[tuple[float, float]] = []  # t_sim, limit (% of max)
        self._mux = 0.0
        self._last_clock_wall = 0.0

        def on_clock(m: Any) -> None:
            self.sim_now = m.clock.sec + m.clock.nanosec * 1e-9
            now = time.monotonic()
            if now - self._last_clock_wall >= 0.1:
                self.clock.append((now, self.sim_now))
                self._last_clock_wall = now

        def on_truth(m: Any) -> None:
            t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
            p = m.pose.pose
            self.poses.append((t, p.position.x, p.position.y, yaw_of(p.orientation)))

        def stamp_age(topic: str):
            def cb(m: Any) -> None:
                if self.sim_now > 0.0:
                    t = m.header.stamp.sec + m.header.stamp.nanosec * 1e-9
                    self.ages[topic].append(self.sim_now - t)

            return cb

        def speed(m: Any) -> float:
            return math.hypot(m.linear.x, 0.3 * m.angular.z)  # 0.3 m: a turn counts too

        def on_mux(m: Any) -> None:
            self._mux = speed(m)

        def on_cm(m: Any) -> None:
            self.cm.append((self.sim_now, self._mux, speed(m)))

        node.create_subscription(Clock, "/clock", on_clock, 10)
        node.create_subscription(Odometry, "/ground_truth/odom", on_truth, 50)
        for topic, type_name in STAMPED.items():
            node.create_subscription(
                get_message(type_name), topic, stamp_age(topic), qos_profile_sensor_data
            )

        def on_limit(m: Any) -> None:
            self.speed_limits.append((self.sim_now, m.speed_limit if m.percentage else math.nan))

        node.create_subscription(SpeedLimit, "/speed_limit", on_limit, 10)
        node.create_subscription(Twist, "/cmd_vel_mux", on_mux, 10)
        node.create_subscription(Twist, "/cmd_vel_cm", on_cm, 10)


def check_use_sim_time(node: Any, timeout_s: float = 2.0) -> list[dict[str, Any]]:
    """use_sim_time of every node in the graph (the ones with parameter services)."""
    import rclpy
    from rcl_interfaces.srv import GetParameters

    rows = []
    me = node.get_fully_qualified_name()
    for name, ns in sorted(node.get_node_names_and_namespaces()):
        fq = f"{ns.rstrip('/')}/{name}"
        if fq == me or name.startswith(("transform_listener_impl", "_")):
            continue
        client = node.create_client(GetParameters, f"{fq}/get_parameters")
        value: Any = "no parameter service"
        if client.wait_for_service(timeout_sec=timeout_s):
            fut = client.call_async(GetParameters.Request(names=["use_sim_time"]))
            rclpy.spin_until_future_complete(node, fut, timeout_sec=timeout_s)
            if fut.done() and fut.result() is not None and fut.result().values:
                value = bool(fut.result().values[0].bool_value)
            else:
                value = "no answer"
        node.destroy_client(client)
        row = {"node": fq, "use_sim_time": value}
        note = NODE_NOTES.get(name) or next(
            (v for k, v in NODE_NOTE_PREFIXES.items() if name.startswith(k)), None
        )
        if note:
            row["note"] = note
        rows.append(row)
    return rows


def launch_problems(log: Path) -> tuple[list[str], list[str]]:
    """Processes that died abnormally: before the runner stopped the launch (these fail
    the run), and during shutdown (recorded only)."""
    during: list[str] = []
    shutdown: list[str] = []
    if not log.exists():
        return during, shutdown
    stopping = False
    for line in log.read_text(encoding="utf-8", errors="replace").splitlines():
        if "user interrupted with ctrl-c" in line:
            stopping = True
        if "process has died" in line and not re.search(r"exit code -?(2|15)\b", line):
            (shutdown if stopping else during).append(line.strip()[:200])
    return during, shutdown


def age_summary(ages: list[float]) -> dict[str, Any]:
    if not ages:
        return {"n": 0}
    return {
        "n": len(ages),
        "median_s": statistics.median(ages),
        "max_abs_s": max(abs(a) for a in ages),
    }


def run_once(args: argparse.Namespace, k: int, goals: list[Goal], boxes: list) -> dict[str, Any]:
    import rclpy
    from rclpy.parameter import Parameter

    seed = args.seed + k
    log = args.out / f"run{k}_launch.log"
    injector_stats = (args.out / f"run{k}_injector.json").resolve()
    launch = Proc(launch_cmd(args, seed, injector_stats), log)
    clock_json = args.out / f"run{k}_clock.json"
    probe = Proc(
        [sys.executable, "-m", "amr_bench.clock_probe", str(clock_json)],
        args.out / f"run{k}_clock_probe.log",
    )
    rclpy.init()
    node = rclpy.create_node(
        "amr_nav_scenario", parameter_overrides=[Parameter("use_sim_time", value=True)]
    )
    rec = Recorder(node)
    result: dict[str, Any] = {"run": k, "seed": seed, "drive": args.drive, "loss": args.loss}
    legs: list[dict[str, Any]] = []
    wall0 = time.monotonic()
    try:
        nav = NavClient(node)
        missing = nav.wait_ready(args.ready_timeout)
        if missing is None:
            missing = check_command_chain(node, CHAIN_TIMEOUT_S)
        result["ready_after_wall_s"] = round(time.monotonic() - wall0, 1)
        if missing is not None:
            result["error"] = f"Nav2 not ready: {missing}"
            return result
        result["use_sim_time"] = check_use_sim_time(node)
        for g in goals:
            i0, c0 = len(rec.poses), len(rec.cm)
            out = nav.go(g, args.goal_timeout)
            poses = rec.poses[max(0, i0 - 1) :]  # include the pose the leg started from
            m = leg_metrics(
                g.name,
                (g.x, g.y, g.yaw),
                out.status,
                out.sim_s,
                out.wall_s,
                out.recoveries,
                poses,
                boxes,
                rec.cm[c0:],
            )
            legs.append(m.row())
            print(
                f"nav_scenario: run {k} {g.name}: {m.status}, success {m.success}, "
                f"{m.sim_s:.1f} s, {m.path_m:.2f} m, clearance {m.min_clearance_m:.2f} m, "
                f"{m.collisions} contacts, {m.recoveries} recoveries",
                flush=True,
            )
        result["clock_rtf"] = rtf(rec.clock)
        # 1 Hz (wall s since the first sample, sim s): where the real-time factor drops.
        w0 = rec.clock[0][0] if rec.clock else 0.0
        result["clock_series"] = [(round(w - w0, 2), round(t, 3)) for w, t in rec.clock[::10]]
        result["stamp_age"] = {t: age_summary(a) for t, a in rec.ages.items()}
        result["speed_limits_seen"] = sorted({round(v, 1) for _, v in rec.speed_limits})
    finally:
        result["legs"] = legs
        with (args.out / f"run{k}_track.csv").open("w", newline="", encoding="utf-8") as f:
            w = csv.writer(f)
            w.writerow(["t_sim", "x", "y", "yaw"])
            w.writerows(
                (f"{t:.3f}", f"{x:.4f}", f"{y:.4f}", f"{a:.4f}") for t, x, y, a in rec.poses
            )
        node.destroy_node()
        rclpy.try_shutdown()
        probe.stop()  # before the launch, so the shutdown is not in its numbers
        launch.stop()
        if clock_json.exists():
            result["clock_delivery"] = json.loads(clock_json.read_text(encoding="utf-8"))
        result["launch_problems"], result["shutdown_crashes"] = launch_problems(log)
        if args.drive == "can":
            result["ecu"] = ecu_summaries(log)
            if injector_stats.exists():
                result["injector"] = json.loads(injector_stats.read_text(encoding="utf-8"))
    return result


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--drive", choices=["gz", "can"], default="gz")
    ap.add_argument("--loss", type=float, default=0.0, help="CAN frame loss (can drive)")
    ap.add_argument("--goals", default="test", help="test, tuning or a YAML path")
    ap.add_argument("--runs", type=int, default=5)
    ap.add_argument("--seed", type=int, default=1, help="loss seed of run 0 (+k for run k)")
    ap.add_argument("--goal-timeout", type=float, default=150.0, help="s (wall) per leg")
    ap.add_argument("--ready-timeout", type=float, default=240.0, help="s (wall)")
    ap.add_argument(
        "--start-retries",
        type=int,
        default=2,
        help="relaunches when Nav2 never becomes ready (recorded as start-up failures)",
    )
    ap.add_argument("--world", type=Path, default=None, help="SDF for the metrics")
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--repo", type=Path, default=Path.cwd())
    args = ap.parse_args(argv)
    if args.drive == "gz" and args.loss:
        ap.error("--loss needs --drive can")

    goals_path = GOAL_SETS.get(args.goals, Path(args.goals))
    try:
        goals_sha = verify_lock(goals_path)
    except LockError as e:
        print(f"nav_scenario: {e}", file=sys.stderr)
        return 2
    goals = load_goals(goals_path)
    world = args.world or (args.repo / "ros2_ws/src/amr_gazebo/worlds/ward.sdf")
    boxes, skipped = load_boxes(world)
    args.out.mkdir(parents=True, exist_ok=True)

    nav_share = args.repo / "ros2_ws/src/amr_navigation"
    configs = [
        goals_path,
        world,
        *(nav_share / "config" / f for f in ("nav2.yaml", "chain.yaml", "ekf.yaml")),
        *(nav_share / "maps" / f for f in ("ward.yaml", "ward.pgm", "speed_mask.pgm")),
        args.repo / "ros2_ws/src/amr_safety/config/safety.yaml",
        args.repo / "ros2_ws/src/amr_bringup/config/controllers.yaml",
    ]
    if args.drive == "can":
        scenario = {0.0: "nominal", 0.01: "loss_1pct", 0.05: "loss_5pct"}[args.loss]
        configs += [
            args.repo / f"ros2_ws/src/amr_fault_injector/scenarios/{scenario}.yaml",
            args.repo / "ros2_ws/src/amr_ecu_sim/config/ecu_sim.yaml",
            args.repo / "ros2_ws/src/amr_bringup/config/can_hardware.yaml",
        ]
    # Collected before the runs: the commit and tree state the runs actually used.
    meta = metadata.collect(
        args.repo,
        ["python3", "-m", "amr_bench.nav_scenario", *(sys.argv[1:] if argv is None else argv)],
        configs=configs,
        seed=args.seed,
        extra={
            "drive": args.drive,
            "loss": args.loss,
            "goals": args.goals,
            "goals_sha256_locked": goals_sha,
            "runs": args.runs,
            "skipped_collisions": skipped,
        },
    )
    rc = 0
    for k in range(args.runs):
        failures: list[dict[str, Any]] = []
        for attempt in range(args.start_retries + 1):
            res = run_once(args, k, goals, boxes)
            if not str(res.get("error", "")).startswith("Nav2 not ready"):
                break
            # A start-up stall is not a navigation result: keep its log, relaunch.
            log = args.out / f"run{k}_launch.log"
            kept = args.out / f"run{k}_start{attempt}_launch.log"
            log.replace(kept)
            failures.append({"attempt": attempt, "error": res["error"], "log": kept.name})
            print(
                f"nav_scenario: run {k}: start-up failure ({res['error']}), relaunching", flush=True
            )
        res["start_failures"] = failures
        (args.out / f"run{k}.json").write_text(json.dumps(res, indent=1) + "\n", encoding="utf-8")
        if "error" in res or res["launch_problems"]:
            print(
                f"nav_scenario: run {k}: {res.get('error', '')} {res['launch_problems']}",
                flush=True,
            )
            rc = 1
    meta["extra"]["finished_utc"] = dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds")
    metadata.write(meta, args.out / "meta.json")
    return rc


if __name__ == "__main__":
    sys.exit(main())
