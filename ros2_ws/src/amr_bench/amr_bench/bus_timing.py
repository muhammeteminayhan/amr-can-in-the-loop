"""Bus-side timing from a candump -L capture of the AMR protocol.

Per interface (each vcan is its own bus):
- WHEEL_CMD period: the host's write() rate as it reaches the bus;
- ECU response: WHEEL_CMD with counter c -> the first WHEEL_FB that echoes c
  (CmdCounterEcho). On vcan this is the ECU simulator's receive-to-send time, bounded
  below by its 1 ms loop; with the fault injector it includes the bridge;
- WHEEL_CMD sequence gaps (counter step != 1) and E2E CRC failures;
- bus load from the exact, bit-stuffed frame lengths, in 1 s windows.

Timestamps come from the capturing socket (candump: SO_TIMESTAMP, CLOCK_REALTIME).
"""

from __future__ import annotations

import argparse
import json
import sys
from collections import defaultdict
from itertools import pairwise
from pathlib import Path
from typing import Any

from amr_bench.can_log import Frame, e2e_counter, e2e_ok, frame_bits, read_log
from amr_bench.stats import summarize

WHEEL_CMD = 0x100
WHEEL_FB = 0x180
PROTOCOL_IDS = {0x010, 0x020, 0x050, 0x100, 0x180, 0x200, 0x700, 0x701}
MAX_RESPONSE_S = 0.1


def cmd_echo(frame: Frame) -> int:
    return (frame.data[1] >> 4) & 0x0F


def ecu_response_times(frames: list[Frame]) -> tuple[list[float], int]:
    """Response times (s) of WHEEL_CMD -> echoing WHEEL_FB, and the unmatched count.

    A match must come before the next WHEEL_CMD with the same counter (16 commands
    later) and within MAX_RESPONSE_S.
    """
    cmds = [f for f in frames if f.can_id == WHEEL_CMD and e2e_ok(f)]
    fbs = [f for f in frames if f.can_id == WHEEL_FB and e2e_ok(f)]
    next_same: list[float] = [float("inf")] * len(cmds)
    seen: dict[int, float] = {}
    for i in range(len(cmds) - 1, -1, -1):
        c = e2e_counter(cmds[i])
        next_same[i] = seen.get(c, float("inf"))
        seen[c] = cmds[i].t
    out: list[float] = []
    unmatched = 0
    j = 0
    for i, cmd in enumerate(cmds):
        while j < len(fbs) and fbs[j].t < cmd.t:
            j += 1
        limit = min(next_same[i], cmd.t + MAX_RESPONSE_S)
        c = e2e_counter(cmd)
        k = j
        found = None
        while k < len(fbs) and fbs[k].t < limit:
            if cmd_echo(fbs[k]) == c:
                found = fbs[k].t - cmd.t
                break
            k += 1
        if found is None:
            unmatched += 1
        else:
            out.append(found)
    return out, unmatched


def sequence_gaps(frames: list[Frame], can_id: int) -> int:
    counters = [e2e_counter(f) for f in frames if f.can_id == can_id and e2e_ok(f)]
    return sum(1 for a, b in pairwise(counters) if (b - a) % 16 != 1)


def bus_load_windows(frames: list[Frame], bitrate: float, window_s: float = 1.0) -> list[float]:
    """Bus load (fraction) of each complete window."""
    if not frames:
        return []
    t0 = frames[0].t
    bits: dict[int, int] = defaultdict(int)
    for f in frames:
        bits[int((f.t - t0) // window_s)] += frame_bits(f.can_id, f.data)
    complete = int((frames[-1].t - t0) // window_s)  # the last window is partial
    return [bits.get(w, 0) / (bitrate * window_s) for w in range(complete)]


def analyze_interface(frames: list[Frame], bitrate: float) -> dict[str, Any]:
    out: dict[str, Any] = {
        "frames": len(frames),
        "duration_s": frames[-1].t - frames[0].t if frames else 0.0,
        "e2e_failures": sum(1 for f in frames if f.can_id in PROTOCOL_IDS and not e2e_ok(f)),
        "unknown_ids": sorted({f.can_id for f in frames} - PROTOCOL_IDS),
        "wheel_cmd_sequence_gaps": sequence_gaps(frames, WHEEL_CMD),
    }
    cmd_t = [f.t for f in frames if f.can_id == WHEEL_CMD]
    if len(cmd_t) > 1:
        out["wheel_cmd_period_us"] = summarize((b - a) * 1e6 for a, b in pairwise(cmd_t)).as_dict()
    resp, unmatched = ecu_response_times(frames)
    out["ecu_response_unmatched"] = unmatched
    if resp:
        out["ecu_response_us"] = summarize(r * 1e6 for r in resp).as_dict()
    loads = bus_load_windows(frames, bitrate)
    if loads:
        out["bus_load_pct"] = {
            "windows": len(loads),
            "mean": 100.0 * sum(loads) / len(loads),
            "max": 100.0 * max(loads),
        }
    return out


def analyze(
    frames: list[Frame],
    bitrate: float = 500_000.0,
    window: tuple[float, float] | None = None,
) -> dict[str, dict[str, Any]]:
    """Per interface; with a window (s, capture clock) only the frames inside it count, so
    start-up (the enable sequence) and shutdown stay out of the statistics."""
    by_iface: dict[str, list[Frame]] = defaultdict(list)
    for f in frames:
        if window is None or window[0] <= f.t <= window[1]:
            by_iface[f.iface].append(f)
    return {iface: analyze_interface(fs, bitrate) for iface, fs in sorted(by_iface.items())}


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("log", type=Path)
    ap.add_argument("--bitrate", type=float, default=500_000.0)
    args = ap.parse_args(argv)
    print(json.dumps(analyze(read_log(args.log), args.bitrate), indent=2))
    return 0


if __name__ == "__main__":
    sys.exit(main())
