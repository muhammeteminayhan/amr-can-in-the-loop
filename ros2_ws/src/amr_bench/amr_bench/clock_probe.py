"""/clock delivery probe: how evenly sim time reaches a ROS node.

    python3 -m amr_bench.clock_probe OUT.json     # until SIGINT / SIGTERM

A process of its own (the scenario runner is too busy to be a fair witness) subscribes
to /clock like the ECU simulator does and records, against CLOCK_MONOTONIC, the gaps
between messages and how much sim time arrives within 100 ms of wall time. A stall
followed by a burst is what tripped the steady-clock heartbeat in M6. Writes JSON at
exit: message count, the largest gaps and bursts, and counts above thresholds.

Once a second it also reads the package power limit the laptop firmware sets (Intel RAPL
over MMIO, readable without root) and the mean CPU clock. On the M6 laptop that limit
drops from 140 W to 10 W under sustained load and every core then runs at 400 MHz for
tens of seconds, which is what lowers Gazebo's real-time factor (results/m6_nav.md notes).
"""

from __future__ import annotations

import collections
import glob
import json
import math
import signal
import sys
import time
from pathlib import Path
from typing import Any

WINDOW_S = 0.1
GAP_THRESHOLDS_MS = (50, 100, 200)
TOP = 5
POWER_LIMIT = "/sys/class/powercap/intel-rapl-mmio:0/constraint_0_power_limit_uw"
CPU_FREQ = "/sys/devices/system/cpu/cpu[0-9]*/cpufreq/scaling_cur_freq"
LOW_LIMIT_W = 15.0
LOW_CLOCK_MHZ = 500.0  # idle cores sit near 800-900 MHz; a power-capped package at 400


def read_int(path: str) -> int | None:
    try:
        with open(path, encoding="ascii") as f:
            return int(f.read().strip())
    except (OSError, ValueError):
        return None


class PowerStats:
    """1 Hz samples of the firmware package power limit (W) and the mean CPU clock (MHz)."""

    def __init__(self, limit_path: str = POWER_LIMIT, freq_glob: str = CPU_FREQ) -> None:
        self.limit_path = limit_path
        self.freq_paths = sorted(glob.glob(freq_glob))
        self.series: list[tuple[float, float, float]] = []  # wall s, limit W, mean MHz

    def sample(self, wall: float) -> None:
        uw = read_int(self.limit_path)
        khz = [v for v in (read_int(p) for p in self.freq_paths) if v is not None]
        self.series.append(
            (
                wall,
                uw / 1e6 if uw is not None else math.nan,
                sum(khz) / len(khz) / 1000.0 if khz else math.nan,
            )
        )

    def summary(self) -> dict[str, Any]:
        if not self.series:
            return {"n": 0}
        w0 = self.series[0][0]
        limits = [lim for _, lim, _ in self.series if not math.isnan(lim)]
        mhz = [m for _, _, m in self.series if not math.isnan(m)]
        return {
            "n": len(self.series),
            "limit_source": self.limit_path,
            "limit_min_w": round(min(limits), 1) if limits else None,
            "limit_max_w": round(max(limits), 1) if limits else None,
            "samples_limit_at_or_below_15w": sum(lim <= LOW_LIMIT_W for lim in limits),
            "mhz_mean_min": round(min(mhz)) if mhz else None,
            "samples_mhz_below_500": sum(m < LOW_CLOCK_MHZ for m in mhz),
            "series": [
                [
                    round(w - w0, 1),
                    None if math.isnan(lim) else round(lim, 1),
                    None if math.isnan(m) else round(m),
                ]
                for w, lim, m in self.series
            ],
        }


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
    power = PowerStats()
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
    next_power = time.monotonic()
    while not stop["now"]:
        rclpy.spin_once(node, timeout_sec=0.05)
        if time.monotonic() >= next_power:
            power.sample(time.monotonic())
            next_power += 1.0
    out.write_text(
        json.dumps({**stats.summary(), "power": power.summary()}, indent=1) + "\n",
        encoding="utf-8",
    )
    node.destroy_node()
    rclpy.try_shutdown()
    return 0


if __name__ == "__main__":
    sys.exit(main())
