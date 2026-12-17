"""Theoretical CAN bus load from the DBC.

Worst-case frame length with bit stuffing, CAN 2.0A (11-bit identifier), from
Davis, Burns, Bril, Lukkien, "Controller Area Network (CAN) schedulability analysis:
refuted, revisited and revised", Real-Time Systems 35(3), 2007:

    bits(n) = 8n + 47 + floor((34 + 8n - 1) / 4)        n = data bytes

47 bits are the fixed fields incl. 3 bits of interframe space; 34 + 8n of them are
exposed to stuffing (at most one stuff bit per 4 after the first). The best case
(no stuffing) is 8n + 47.

Usage:
    python3 -m amr_bench.busload --dbc amr.dbc --rates 100 250 500 --out results/busload.md
"""

from __future__ import annotations

import argparse
import sys
from dataclasses import dataclass
from pathlib import Path

from amr_bench import metadata

# Messages whose rate follows the controller_manager update rate. WHEEL_FB is sent
# once per accepted WHEEL_CMD (fb_on_command) and at least every 10 ms.
CONTROLLER_RATE_MESSAGES = {"WHEEL_CMD", "WHEEL_FB"}
# Event messages: counted at their repetition rate only while active.
EVENT_RATES_HZ = {"ESTOP_CMD": 20.0, "ECU_FAULT": 0.0, "MODE_REQ": 0.0}


def frame_bits_worst(n_bytes: int, extended: bool = False) -> int:
    g = 54 if extended else 34
    return 8 * n_bytes + (67 if extended else 47) + (g + 8 * n_bytes - 1) // 4


def frame_bits_best(n_bytes: int, extended: bool = False) -> int:
    return 8 * n_bytes + (67 if extended else 47)


@dataclass
class Row:
    name: str
    frame_id: int
    dlc: int
    rate_hz: float
    bits_worst: int
    bits_best: int

    def kbit_s(self, worst: bool = True) -> float:
        return (self.bits_worst if worst else self.bits_best) * self.rate_hz / 1000.0


def rows_for(db, controller_rate_hz: float, estop_active: bool) -> list[Row]:
    rows = []
    for m in sorted(db.messages, key=lambda m: m.frame_id):
        if m.name in CONTROLLER_RATE_MESSAGES:
            rate = max(controller_rate_hz, 1000.0 / (m.cycle_time or 10))
        elif m.name in EVENT_RATES_HZ:
            rate = EVENT_RATES_HZ[m.name] if (m.name == "ESTOP_CMD" and estop_active) else 0.0
        else:
            rate = 1000.0 / m.cycle_time if m.cycle_time else 0.0
        rows.append(
            Row(
                m.name,
                m.frame_id,
                m.length,
                rate,
                frame_bits_worst(m.length, m.is_extended_frame),
                frame_bits_best(m.length, m.is_extended_frame),
            )
        )
    return rows


def load_percent(rows: list[Row], bitrate: float, worst: bool = True) -> float:
    return 100.0 * sum(r.kbit_s(worst) for r in rows) * 1000.0 / bitrate


def render(db, rates: list[float], bitrate: float, meta: dict | None) -> str:
    out = [
        "# Theoretical CAN bus load",
        "",
        f"Bit rate {bitrate / 1000:.0f} kbit/s, CAN 2.0A. Worst case includes the maximum "
        "number of stuff bits; best case has none. E-stop counted as active (20 Hz) "
        "for the worst case. Event frames (ECU_FAULT, MODE_REQ) are negligible.",
        "",
        "| controller rate | frames/s | load best case | load worst case |",
        "|---:|---:|---:|---:|",
    ]
    for rate in rates:
        rows_w = rows_for(db, rate, estop_active=True)
        rows_b = rows_for(db, rate, estop_active=False)
        fps = sum(r.rate_hz for r in rows_w)
        out.append(
            f"| {rate:.0f} Hz | {fps:.0f} | {load_percent(rows_b, bitrate, worst=False):.1f} % "
            f"| {load_percent(rows_w, bitrate, worst=True):.1f} % |"
        )
    out += [
        "",
        f"Per message at {rates[-1]:.0f} Hz:",
        "",
        "| id | message | DLC | rate | bits (best/worst) | kbit/s worst |",
        "|---:|---|---:|---:|---:|---:|",
    ]
    for r in rows_for(db, rates[-1], estop_active=True):
        out.append(
            f"| 0x{r.frame_id:03X} | {r.name} | {r.dlc} | {r.rate_hz:.0f} Hz | "
            f"{r.bits_best}/{r.bits_worst} | {r.kbit_s():.1f} |"
        )
    if meta is not None:
        out += ["", metadata.markdown_footer(meta)]
    return "\n".join(out) + "\n"


def main(argv: list[str] | None = None) -> int:
    import cantools

    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--dbc", required=True, type=Path)
    ap.add_argument("--rates", nargs="+", type=float, default=[100.0, 250.0, 500.0])
    ap.add_argument("--bitrate", type=float, default=500_000.0)
    ap.add_argument("--out", type=Path)
    ap.add_argument("--repo", type=Path, default=Path.cwd())
    args = ap.parse_args(argv)

    db = cantools.database.load_file(str(args.dbc))
    meta = metadata.collect(
        args.repo, ["python3", "-m", "amr_bench.busload", *sys.argv[1:]], configs=[args.dbc]
    )
    text = render(db, args.rates, args.bitrate, meta)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(text, encoding="utf-8")
        metadata.write(meta, args.out.with_suffix(".meta.json"))
    print(text, end="")
    return 0


if __name__ == "__main__":
    sys.exit(main())
