"""/clock delivery probe: how evenly sim time reaches a ROS node.

    python3 -m amr_bench.clock_probe OUT.json     # until SIGINT / SIGTERM

A process of its own (the scenario runner is too busy to be a fair witness) subscribes
to /clock like the ECU simulator does and records, against CLOCK_MONOTONIC, the gaps
between messages and how much sim time arrives within 100 ms of wall time. A stall
followed by a burst is what tripped the steady-clock heartbeat in M6. Writes JSON at
exit: message count, the largest gaps and bursts, and counts above thresholds.
"""

from __future__ import annotations

import collections
import json
import signal
import sys
import time
from pathlib import Path
from typing import Any

WINDOW_S = 0.1
GAP_THRESHOLDS_MS = (50, 100, 200)
TOP = 5


class ClockStats:
    """Online statistics over (wall s, sim s) samples in arrival order."""

    def __init__(self) -> None:
        self.n = 0
        self.first: tuple[float, float] | None = None
        self.last: tuple[float, float] | None = None
        self.window: collections.deque[tuple[float, float]] = collections.deque()
        self.gaps: list[tuple[float, float, float]] = []  # gap s, wall s, sim s
        self.bursts: list[tuple[float, float, float]] = []  # sim s in WINDOW_S, wall, sim
        self.gap_counts = dict.fromkeys(GAP_THRESHOLDS_MS, 0)
        self.backwards = 0

    def add(self, wall: float, sim: float) -> None:
        self.n += 1
        if self.first is None:
            self.first = (wall, sim)
        if self.last is not None:
            gap = wall - self.last[0]
            for ms in GAP_THRESHOLDS_MS:
                if gap * 1000.0 > ms:
                    self.gap_counts[ms] += 1
            self._keep(self.gaps, (gap, wall, sim))
            if sim < self.last[1]:
                self.backwards += 1
        self.last = (wall, sim)
        self.window.append((wall, sim))
        while wall - self.window[0][0] > WINDOW_S:
            self.window.popleft()
        self._keep(self.bursts, (sim - self.window[0][1], wall, sim))

    @staticmethod
    def _keep(top: list[tuple[float, float, float]], item: tuple[float, float, float]) -> None:
        if len(top) < TOP:
            top.append(item)
            top.sort(reverse=True)
        elif item[0] > top[-1][0]:
            top[-1] = item
            top.sort(reverse=True)

    def summary(self) -> dict[str, Any]:
        if self.first is None or self.last is None:
            return {"n": 0}
        w0 = self.first[0]
        return {
            "n": self.n,
            "wall_s": round(self.last[0] - w0, 3),
            "sim_s": round(self.last[1] - self.first[1], 3),
            "max_gap_ms": round(1000.0 * self.gaps[0][0], 1) if self.gaps else 0.0,
            "gaps_over_ms": {str(k): v for k, v in self.gap_counts.items()},
            "max_sim_ms_per_100ms_wall": round(1000.0 * self.bursts[0][0], 1)
            if self.bursts
            else 0.0,
            "top_gaps": [
                {"gap_ms": round(g * 1000, 1), "wall_s": round(w - w0, 2), "sim_s": round(s, 3)}
                for g, w, s in self.gaps
            ],
            "top_bursts": [
                {"sim_ms": round(b * 1000, 1), "wall_s": round(w - w0, 2), "sim_s": round(s, 3)}
                for b, w, s in self.bursts
            ],
            "backwards": self.backwards,
        }


def main(argv: list[str] | None = None) -> int:
    args = sys.argv[1:] if argv is None else argv
    if len(args) != 1:
        print(__doc__.splitlines()[2].strip(), file=sys.stderr)
        return 2
    out = Path(args[0])

    import rclpy
    from rclpy.qos import HistoryPolicy, QoSProfile, ReliabilityPolicy
    from rclpy.signals import SignalHandlerOptions
    from rosgraph_msgs.msg import Clock

    stats = ClockStats()
    rclpy.init(signal_handler_options=SignalHandlerOptions.NO)
    node = rclpy.create_node("amr_clock_probe")
    qos = QoSProfile(
        depth=1000, reliability=ReliabilityPolicy.BEST_EFFORT, history=HistoryPolicy.KEEP_LAST
    )
    node.create_subscription(
        Clock,
        "/clock",
        lambda m: stats.add(time.monotonic(), m.clock.sec + m.clock.nanosec * 1e-9),
        qos,
    )
    stop = {"now": False}

    def on_signal(_sig: int, _frame: Any) -> None:
        stop["now"] = True

    signal.signal(signal.SIGINT, on_signal)
    signal.signal(signal.SIGTERM, on_signal)
    while not stop["now"]:
        rclpy.spin_once(node, timeout_sec=0.05)
    out.write_text(json.dumps(stats.summary(), indent=1) + "\n", encoding="utf-8")
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
