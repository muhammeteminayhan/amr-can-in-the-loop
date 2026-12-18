"""Command latency: velocity command published -> WHEEL_CMD frame on the bus.

``probe`` (a ROS node) publishes geometry_msgs/Twist at 50 Hz and steps the linear
velocity between two values every ``step_period`` seconds, logging the wall-clock time
of the first publish of every step (time.time(): CLOCK_REALTIME, the clock candump's
socket timestamps use). ``analyze`` then finds, for every step, the first WHEEL_CMD on
the bus whose left wheel command departs from the steady value before the step.

The latency therefore covers DDS delivery, the wait for the next controller-manager
cycle, diff_drive_controller and the hardware interface's write(); the frame's socket
timestamp marks the end. Steps where the command was not steady before the step are
skipped and counted.
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
import time
from bisect import bisect_left
from pathlib import Path
from typing import Any

from amr_bench.can_log import Frame, e2e_ok, read_log
from amr_bench.stats import summarize

WHEEL_CMD = 0x100
SCALE_RAD_S = 0.001


def left_cmd(frame: Frame) -> float:
    return int.from_bytes(frame.data[2:4], "little", signed=True) * SCALE_RAD_S


def step_latencies(
    step_times: list[float], frames: list[Frame], tol: float = 0.0015, max_s: float = 0.5
) -> tuple[list[float], int]:
    """Latencies (s) of the steps and the number of skipped steps."""
    cmds = [f for f in frames if f.can_id == WHEEL_CMD and e2e_ok(f)]
    times = [f.t for f in cmds]
    out: list[float] = []
    skipped = 0
    for ts in step_times:
        i = bisect_left(times, ts)
        if i < 2 or i >= len(cmds):
            skipped += 1
            continue
        before = left_cmd(cmds[i - 1])
        if abs(left_cmd(cmds[i - 2]) - before) > tol:
            skipped += 1  # not steady before the step
            continue
        found = None
        for f in cmds[i:]:
            if f.t - ts > max_s:
                break
            if abs(left_cmd(f) - before) > tol:
                found = f.t - ts
                break
        if found is None:
            skipped += 1
        else:
            out.append(found)
    return out, skipped


def read_steps(path: Path) -> list[float]:
    with path.open(encoding="ascii") as f:
        return [float(row["t_wall"]) for row in csv.DictReader(f)]


def analyze(steps_csv: Path, candump_log: Path, iface: str | None = None) -> dict[str, Any]:
    frames = [f for f in read_log(candump_log) if iface is None or f.iface == iface]
    lat, skipped = step_latencies(read_steps(steps_csv), frames)
    out: dict[str, Any] = {"steps": len(lat) + skipped, "skipped": skipped}
    if lat:
        out["latency_us"] = summarize(x * 1e6 for x in lat).as_dict()
    return out


def probe(argv: list[str]) -> int:
    import rclpy
    from geometry_msgs.msg import Twist

    ap = argparse.ArgumentParser(prog="cmd_latency probe")
    ap.add_argument("--topic", default="/diff_drive_controller/cmd_vel_unstamped")
    ap.add_argument("--duration", type=float, default=60.0)
    ap.add_argument("--step-period", type=float, default=0.5)
    ap.add_argument("--rate", type=float, default=50.0)
    ap.add_argument("--values", type=float, nargs=2, default=[0.2, 0.3])
    ap.add_argument("--out", type=Path, required=True)
    args = ap.parse_args(argv)

    rclpy.init()
    node = rclpy.create_node("cmd_latency_probe")
    pub = node.create_publisher(Twist, args.topic, 10)
    rows: list[tuple[float, float]] = []
    msg = Twist()
    t_end = time.monotonic() + args.duration
    next_pub = time.monotonic()
    next_step = next_pub + args.step_period
    k = 0
    try:
        while time.monotonic() < t_end:
            now = time.monotonic()
            if now < next_pub:
                time.sleep(next_pub - now)
            step = time.monotonic() >= next_step
            if step:
                k += 1
                next_step += args.step_period
            msg.linear.x = args.values[k % 2]
            t_wall = time.time()
            pub.publish(msg)
            if step:
                rows.append((t_wall, msg.linear.x))
            next_pub += 1.0 / args.rate
    finally:
        msg.linear.x = 0.0
        pub.publish(msg)
        node.destroy_node()
        rclpy.shutdown()
    args.out.parent.mkdir(parents=True, exist_ok=True)
    with args.out.open("w", encoding="ascii", newline="") as f:
        w = csv.writer(f)
        w.writerow(["t_wall", "linear_x"])
        w.writerows(rows)
    return 0


def main(argv: list[str] | None = None) -> int:
    argv = sys.argv[1:] if argv is None else argv
    if argv and argv[0] == "probe":
        return probe(argv[1:])
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("steps_csv", type=Path)
    ap.add_argument("candump_log", type=Path)
    ap.add_argument("--iface")
    args = ap.parse_args(argv)
    print(json.dumps(analyze(args.steps_csv, args.candump_log, args.iface), indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
