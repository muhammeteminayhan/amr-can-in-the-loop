"""Controller-manager loop timing from loop_probe CSV files.

loop_probe stamps CLOCK_MONOTONIC in every update() of the real controller-manager loop.
The stock Humble ros2_control_node (2.54.4, src/ros2_control_node.cpp) runs read(),
update(), write() and then sleeps until a fixed grid: ``next_iteration_time += period;
std::this_thread::sleep_until(next_iteration_time)``. Three views of the same samples:

- period: time between consecutive update() calls;
- |jitter|: absolute deviation of the period from the nominal period;
- lateness: how late each update() ran against the fixed grid. The grid phase is not
  observable, so lateness is relative to the earliest sample of the run: a lower bound
  of the true wake-up latency (it misses the constant part: wake-up + read()).

Periods longer than 1.5 nominal periods are counted as overruns (a late cycle; the grid
then makes the next cycles run back to back to catch up).
"""

from __future__ import annotations

import argparse
import json
import sys
from dataclasses import dataclass, field
from itertools import pairwise
from pathlib import Path
from typing import Any

from amr_bench.stats import summarize

OVERRUN_FACTOR = 1.5


@dataclass
class ProbeRun:
    update_rate_hz: float
    dropped: int
    mono_ns: list[int]
    cm_ns: list[int] = field(default_factory=list)  # controller-manager time (system clock)


def read_probe_csv(path: Path, rate_hz: float | None = None) -> ProbeRun:
    """rate_hz replaces the header's rate when given (the header holds the controller's
    own update_rate parameter, 0 = every controller-manager cycle)."""
    lines = path.read_text(encoding="ascii").splitlines()
    if not lines or not lines[0].startswith("# loop_probe"):
        raise ValueError(f"{path}: not a loop_probe CSV")
    meta = dict(item.split("=", 1) for item in lines[0].split() if "=" in item)
    rate = float(rate_hz) if rate_hz else float(meta["update_rate_hz"])
    if rate <= 0.0:
        raise ValueError(f"{path}: update_rate_hz={rate}")
    if lines[1].strip() != "mono_ns,cm_time_ns,period_ns":
        raise ValueError(f"{path}: unexpected header {lines[1]!r}")
    rows = [line.split(",") for line in lines[2:] if line.strip()]
    return ProbeRun(
        update_rate_hz=rate,
        dropped=int(meta.get("dropped", 0)),
        mono_ns=[int(r[0]) for r in rows],
        cm_ns=[int(r[1]) for r in rows],
    )


def after_warmup(run: ProbeRun, warmup_s: float) -> list[int]:
    if len(run.mono_ns) < 3:
        raise ValueError("fewer than 3 samples")
    t0 = run.mono_ns[0]
    t = [x for x in run.mono_ns if (x - t0) >= warmup_s * 1e9]
    if len(t) < 3:
        raise ValueError("fewer than 3 samples after the warm-up")
    return t


def wall_window(run: ProbeRun, warmup_s: float = 1.0) -> tuple[float, float]:
    """The measured interval on the system clock (s), as candump timestamps are: from the
    first sample after the warm-up to the last sample. Without sim time the controller
    manager's time is the system clock."""
    if len(run.cm_ns) != len(run.mono_ns) or not run.cm_ns:
        raise ValueError("no controller-manager timestamps")
    t0 = run.mono_ns[0]
    first = next(i for i, x in enumerate(run.mono_ns) if (x - t0) >= warmup_s * 1e9)
    return run.cm_ns[first] / 1e9, run.cm_ns[-1] / 1e9


def period_deviation_us(run: ProbeRun, warmup_s: float = 1.0) -> list[float]:
    """Period minus the nominal period, per cycle (us)."""
    nominal_us = 1e6 / run.update_rate_hz
    t = after_warmup(run, warmup_s)
    return [(b - a) / 1e3 - nominal_us for a, b in pairwise(t)]


def analyze(run: ProbeRun, warmup_s: float = 1.0) -> dict[str, Any]:
    """Statistics in microseconds; the first warmup_s seconds are discarded."""
    t = after_warmup(run, warmup_s)
    nominal_ns = 1e9 / run.update_rate_hz
    periods_us = [(b - a) / 1e3 for a, b in pairwise(t)]
    offsets = [x - k * nominal_ns for k, x in enumerate(t)]
    base = min(offsets)
    lateness_us = [(o - base) / 1e3 for o in offsets]
    nominal_us = nominal_ns / 1e3
    return {
        "update_rate_hz": run.update_rate_hz,
        "nominal_period_us": nominal_us,
        "duration_s": (t[-1] - t[0]) / 1e9,
        "cycles": len(periods_us),
        "dropped": run.dropped,
        "period_us": summarize(periods_us).as_dict(),
        "abs_jitter_us": summarize(abs(p - nominal_us) for p in periods_us).as_dict(),
        "lateness_us": summarize(lateness_us).as_dict(),
        "overruns": sum(1 for p in periods_us if p > OVERRUN_FACTOR * nominal_us),
    }


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("csv", type=Path)
    ap.add_argument("--warmup", type=float, default=1.0)
    args = ap.parse_args(argv)
    print(json.dumps(analyze(read_probe_csv(args.csv), args.warmup), indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
