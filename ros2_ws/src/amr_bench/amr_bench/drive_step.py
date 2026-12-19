"""M6 drive-chain step response: Nav2's command chain without the planner.

    python3 -m amr_bench.drive_step --drive gz --out results/raw/m6_step/gz
    python3 -m amr_bench.drive_step --drive can --loss 0.05 --out results/raw/m6_step/can5

Starts the same simulation as nav_scenario (sim_nav.launch.py, robot at the origin, Nav2
idle) and publishes speed steps on /teleop_vel, twist_mux's priority input. A step goes
through the Collision Monitor, the safety supervisor (50 Hz) and the diff-drive
controller (100 Hz, acceleration limits) into the drive: Gazebo's joint velocity
interface (gz) or CAN -> ECU -> motor model -> Gazebo joint (can). Recorded on the
/clock time base: the command at the controller's input, the controller's odometry
(what the host measures) and Gazebo's ground-truth pose (50 Hz). Per step edge: the time
from the controller's input to 10/50/90 % of the step, in the true and in the measured
velocity, and the steady-state mean and spread. The difference between the conditions
is what the drive chain adds to what the planner sees.
"""

from __future__ import annotations

import argparse
import bisect
import csv
import datetime as dt
import itertools
import json
import math
import statistics
import sys
import time
from dataclasses import asdict, dataclass
from pathlib import Path
from typing import Any

from amr_bench import metadata
from amr_bench.nav_metrics import wrap
from amr_bench.nav_scenario import ecu_summaries, launch_cmd, launch_problems, yaw_of
from amr_bench.run_m4 import Proc

# One cycle of holds (s, vx m/s, wz rad/s): forward, stop, turn left, stop, turn right,
# stop. The heading comes back; the robot moves ~0.9 m along the corridor per cycle.
CYCLE = (
    (3.0, 0.3, 0.0),
    (2.0, 0.0, 0.0),
    (2.5, 0.0, 0.8),
    (2.0, 0.0, 0.0),
    (2.5, 0.0, -0.8),
    (2.0, 0.0, 0.0),
)
LEAD_S = 3.0  # zero command before the first step
STEADY_S = 1.0  # steady state: the last second of a hold
LEVELS = (0.1, 0.5, 0.9)
CHAIN_TIMEOUT_S = 30.0  # wall; see nav_client.check_command_chain

Series = list[tuple[float, float, float]]  # t_sim, vx, wz


def holds(cycles: int) -> list[tuple[float, float, float]]:
    """(start s after the sequence starts, vx, wz) of every hold, then an end marker."""
    out = [(0.0, 0.0, 0.0)]
    t = LEAD_S
    for _ in range(cycles):
        for hold, vx, wz in CYCLE:
            out.append((t, vx, wz))
            t += hold
    out.append((t, 0.0, 0.0))
    return out


def body_rates(poses: list[tuple[float, float, float, float]]) -> Series:
    """Forward speed and yaw rate from consecutive poses (t, x, y, yaw), at the midpoints."""
    out: Series = []
    for (t0, x0, y0, a0), (t1, x1, y1, a1) in itertools.pairwise(poses):
        step = t1 - t0
        if step <= 1e-6:
            continue
        da = wrap(a1 - a0)
        a = a0 + 0.5 * da
        v = (math.cos(a) * (x1 - x0) + math.sin(a) * (y1 - y0)) / step
        out.append((0.5 * (t0 + t1), v, da / step))
    return out


def crossing(
    series: list[tuple[float, float]],
    t_from: float,
    t_to: float,
    start: float,
    end: float,
    level: float,
) -> float | None:
    """First time in [t_from, t_to] at which the value has gone `level` of the way from
    `start` to `end`, interpolated between samples."""
    span = end - start
    prev: tuple[float, float] | None = None
    for t, v in series:
        if t > t_to:
            break
        f = (v - start) / span
        if t >= t_from and f >= level:
            if prev is not None and prev[1] < level:
                return prev[0] + (level - prev[1]) * (t - prev[0]) / (f - prev[1])
            return t
        prev = (t, f)
    return None


@dataclass
class Edge:
    kind: str  # "v start", "v stop", "w start", "w stop"
    start: float
    end: float
    t_sched: float  # sim s when the runner switched the command
    t_cmd: float | None  # ... and when it reached the diff-drive controller's input
    true_s: dict[str, float | None]  # level -> s after t_cmd, ground truth
    odom_s: dict[str, float | None]  # level -> s after t_cmd, controller odometry
    steady_mean: float | None
    steady_std: float | None
    overshoot: float | None  # peak beyond the step, fraction of the step


def channel(series: Series, ch: str) -> list[tuple[float, float]]:
    i = 1 if ch == "v" else 2
    return [(s[0], s[i]) for s in series]


def edge_metrics(
    changes: Series, t_end: float, cmd: Series, truth: Series, odom: Series
) -> list[Edge]:
    """One Edge per command change. `changes` are the commanded holds (t_sim, vx, wz) in
    order; `t_end` ends the last hold."""
    edges: list[Edge] = []
    for i in range(1, len(changes)):
        (_, v0, w0), (t_s, v1, w1) = changes[i - 1], changes[i]
        hold_end = changes[i + 1][0] if i + 1 < len(changes) else t_end
        ch, a, b = ("v", v0, v1) if v1 != v0 else ("w", w0, w1)
        if a == b:
            continue
        kind = f"{ch} {'stop' if b == 0.0 else 'start'}"
        c_ser = channel(cmd, ch)
        t_cmd = next(
            (t for t, v in c_ser if t >= t_s - 1e-3 and (v - a) / (b - a) >= 0.5 and t < hold_end),
            None,
        )
        true_s: dict[str, float | None] = {}
        odom_s: dict[str, float | None] = {}
        mean = std = over = None
        if t_cmd is not None:
            tr, od = channel(truth, ch), channel(odom, ch)
            for lv in LEVELS:
                x = crossing(tr, t_cmd - 0.05, hold_end, a, b, lv)
                true_s[f"{lv:.1f}"] = None if x is None else x - t_cmd
                y = crossing(od, t_cmd - 0.05, hold_end, a, b, lv)
                odom_s[f"{lv:.1f}"] = None if y is None else y - t_cmd
            steady = [v for t, v in tr if hold_end - STEADY_S <= t <= hold_end]
            if len(steady) >= 2:
                mean, std = statistics.fmean(steady), statistics.pstdev(steady)
            window = [(v - a) / (b - a) for t, v in tr if t_cmd <= t <= hold_end]
            if window:
                over = max(window) - 1.0
        edges.append(Edge(kind, a, b, t_s, t_cmd, true_s, odom_s, mean, std, over))
    return edges


def run_once(args: argparse.Namespace, k: int) -> dict[str, Any]:
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from rclpy.parameter import Parameter
    from rosgraph_msgs.msg import Clock

    from amr_bench.nav_client import NavClient, check_command_chain

    seed = args.seed + k
    log = args.out / f"run{k}_launch.log"
    injector_stats = (args.out / f"run{k}_injector.json").resolve()
    launch = Proc(launch_cmd(args, seed, injector_stats), log)
    rclpy.init()
    node = rclpy.create_node(
        "amr_drive_step", parameter_overrides=[Parameter("use_sim_time", value=True)]
    )
    now = {"sim": 0.0}
    cmd: Series = []
    odom: Series = []
    poses: list[tuple[float, float, float, float]] = []

    def on_clock(m: Any) -> None:
        now["sim"] = m.clock.sec + m.clock.nanosec * 1e-9

    def on_cmd(m: Any) -> None:
        cmd.append((now["sim"], m.linear.x, m.angular.z))

    def stamp(m: Any) -> float:
        return m.header.stamp.sec + m.header.stamp.nanosec * 1e-9

    def on_odom(m: Any) -> None:
        odom.append((stamp(m), m.twist.twist.linear.x, m.twist.twist.angular.z))

    def on_truth(m: Any) -> None:
        p = m.pose.pose
        poses.append((stamp(m), p.position.x, p.position.y, yaw_of(p.orientation)))

    node.create_subscription(Clock, "/clock", on_clock, 10)
    node.create_subscription(Twist, "/diff_drive_controller/cmd_vel_unstamped", on_cmd, 50)
    node.create_subscription(Odometry, "/diff_drive_controller/odom", on_odom, 50)
    node.create_subscription(Odometry, "/ground_truth/odom", on_truth, 50)
    pub = node.create_publisher(Twist, "/teleop_vel", 10)
    result: dict[str, Any] = {"run": k, "seed": seed, "drive": args.drive, "loss": args.loss}
    changes: Series = []
    t_end = 0.0
    try:
        missing = NavClient(node).wait_ready(args.ready_timeout)
        if missing is None:
            missing = check_command_chain(node, CHAIN_TIMEOUT_S, topic_in="/teleop_vel")
        if missing is not None:
            result["error"] = f"Nav2 not ready: {missing}"
            return result
        plan = holds(args.cycles)
        starts = [h[0] for h in plan]
        total = plan[-1][0]
        t0 = now["sim"]
        current: tuple[float, float] | None = None
        last_pub = 0.0
        wall_limit = time.monotonic() + 4.0 * total + 60.0
        while now["sim"] - t0 < total and time.monotonic() < wall_limit:
            rclpy.spin_once(node, timeout_sec=0.002)
            i = bisect.bisect_right(starts, now["sim"] - t0) - 1
            target = (plan[i][1], plan[i][2])
            fresh = target != current
            if fresh:
                current = target
                changes.append((now["sim"], *target))
            if fresh or time.monotonic() - last_pub >= 0.02:
                msg = Twist()
                msg.linear.x, msg.angular.z = target
                pub.publish(msg)
                last_pub = time.monotonic()
        t_end = now["sim"]
        if t_end - t0 < total:
            result["error"] = "sequence did not finish within the wall-time limit"
        stop = time.monotonic() + 1.0
        while time.monotonic() < stop:  # zero, and let the last samples arrive
            pub.publish(Twist())
            rclpy.spin_once(node, timeout_sec=0.02)
    finally:
        truth = body_rates(poses)
        edges = edge_metrics(changes, t_end, cmd, truth, odom)
        result["edges"] = [asdict(e) for e in edges]
        for name, rows, head in (
            ("cmd", cmd, ("t_sim", "vx", "wz")),
            ("odom", odom, ("t_sim", "vx", "wz")),
            ("truth", truth, ("t_sim", "vx", "wz")),
            ("changes", changes, ("t_sim", "vx", "wz")),
        ):
            with (args.out / f"run{k}_{name}.csv").open("w", newline="", encoding="utf-8") as f:
                w = csv.writer(f)
                w.writerow(head)
                w.writerows((f"{t:.4f}", f"{a:.4f}", f"{b:.4f}") for t, a, b in rows)
        node.destroy_node()
        rclpy.try_shutdown()
        launch.stop()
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
    ap.add_argument("--runs", type=int, default=2)
    ap.add_argument("--cycles", type=int, default=5, help="step cycles per run")
    ap.add_argument("--seed", type=int, default=1, help="loss seed of run 0 (+k for run k)")
    ap.add_argument("--ready-timeout", type=float, default=240.0, help="s (wall)")
    ap.add_argument(
        "--start-retries",
        type=int,
        default=2,
        help="relaunches when the stack never becomes ready (recorded as start-up failures)",
    )
    ap.add_argument("--out", type=Path, required=True)
    ap.add_argument("--repo", type=Path, default=Path.cwd())
    args = ap.parse_args(argv)
    if args.drive == "gz" and args.loss:
        ap.error("--loss needs --drive can")
    args.out.mkdir(parents=True, exist_ok=True)
    src = args.repo / "ros2_ws/src"
    configs = [
        src / "amr_navigation/config/chain.yaml",
        src / "amr_safety/config/safety.yaml",
        src / "amr_bringup/config/controllers.yaml",
    ]
    if args.drive == "can":
        scenario = {0.0: "nominal", 0.01: "loss_1pct", 0.05: "loss_5pct"}[args.loss]
        configs += [
            src / f"amr_fault_injector/scenarios/{scenario}.yaml",
            src / "amr_ecu_sim/config/ecu_sim.yaml",
            src / "amr_bringup/config/can_hardware.yaml",
        ]
    meta = metadata.collect(
        args.repo,
        ["python3", "-m", "amr_bench.drive_step", *(sys.argv[1:] if argv is None else argv)],
        configs=configs,
        seed=args.seed,
        extra={"drive": args.drive, "loss": args.loss, "runs": args.runs, "cycles": args.cycles},
    )
    rc = 0
    for k in range(args.runs):
        failures: list[dict[str, Any]] = []
        for attempt in range(args.start_retries + 1):
            res = run_once(args, k)
            if not str(res.get("error", "")).startswith("Nav2 not ready"):
                break
            kept = args.out / f"run{k}_start{attempt}_launch.log"
            (args.out / f"run{k}_launch.log").replace(kept)
            failures.append({"attempt": attempt, "error": res["error"], "log": kept.name})
            print(
                f"drive_step: run {k}: start-up failure ({res['error']}), relaunching", flush=True
            )
        res["start_failures"] = failures
        (args.out / f"run{k}.json").write_text(json.dumps(res, indent=1) + "\n", encoding="utf-8")
        bad = [e for e in res.get("edges", []) if e["t_cmd"] is None]
        print(
            f"drive_step: run {k}: {len(res.get('edges', []))} edges, {len(bad)} without a "
            f"command at the controller {res.get('error', '')} {res['launch_problems']}",
            flush=True,
        )
        if "error" in res or res["launch_problems"] or bad:
            rc = 1
    meta["extra"]["finished_utc"] = dt.datetime.now(dt.timezone.utc).isoformat(timespec="seconds")
    metadata.write(meta, args.out / "meta.json")
    return rc


if __name__ == "__main__":
    sys.exit(main())
