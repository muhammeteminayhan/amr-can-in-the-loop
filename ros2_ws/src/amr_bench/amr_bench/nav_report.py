"""M6 results: the condition folders written by nav_scenario -> one Markdown report,
its metadata and a trajectory figure.

    python3 -m amr_bench.nav_report results/raw/m6/gz results/raw/m6/can results/raw/m6/can5 \\
        --out results/m6_nav

Everything is recomputed from the raw run files; nothing is typed in by hand.
"""

from __future__ import annotations

import argparse
import csv
import json
import math
import re
import statistics
import sys
from dataclasses import dataclass, field
from pathlib import Path
from typing import Any

from amr_bench import metadata
from amr_bench.nav_metrics import SUCCESS_XY_M

COLORS = ["#257de0", "#f47230", "#00b894"]  # categorical slots 1-3, validated as a set


@dataclass
class Condition:
    path: Path
    meta: dict[str, Any]
    runs: list[dict[str, Any]] = field(default_factory=list)

    @property
    def drive(self) -> str:
        return self.meta.get("extra", {}).get("drive", "?")

    @property
    def loss(self) -> float:
        return float(self.meta.get("extra", {}).get("loss", 0.0))

    @property
    def label(self) -> str:
        if self.drive == "gz":
            return "gz (ideal drive)"
        return "can" if self.loss == 0 else f"can + {self.loss * 100:g} % loss"


def load_condition(path: Path) -> Condition:
    meta = json.loads((path / "meta.json").read_text(encoding="utf-8"))
    runs = [
        json.loads(p.read_text(encoding="utf-8"))
        for p in sorted(path.glob("run*.json"), key=lambda p: int(re.sub(r"\D", "", p.stem)))
        if re.fullmatch(r"run\d+", p.stem)
    ]
    return Condition(path, meta, runs)


def _median(xs: list[float]) -> float:
    xs = [x for x in xs if not math.isnan(x)]
    return statistics.median(xs) if xs else math.nan


def _f(x: float, nd: int = 1) -> str:
    return "–" if x is None or (isinstance(x, float) and math.isnan(x)) else f"{x:.{nd}f}"


def goal_names(conds: list[Condition]) -> list[str]:
    names: list[str] = []
    for c in conds:
        for r in c.runs:
            for leg in r.get("legs", []):
                if leg["goal"] not in names:
                    names.append(leg["goal"])
    return names


def summarize(c: Condition, n_goals: int) -> dict[str, Any]:
    legs = [leg for r in c.runs for leg in r.get("legs", [])]
    planned = len(c.runs) * n_goals
    # Mission totals only from runs where every leg succeeded (others are not comparable).
    complete = [
        r
        for r in c.runs
        if len(r.get("legs", [])) == n_goals and all(leg["success"] for leg in r["legs"])
    ]
    rtfs = [r["clock_rtf"]["overall"] for r in c.runs if "clock_rtf" in r]
    rtf_min = [r["clock_rtf"]["min_window"] for r in c.runs if "clock_rtf" in r]
    return {
        "runs": len(c.runs),
        "planned": planned,
        "legs": len(legs),
        "success": sum(1 for leg in legs if leg["success"]),
        "nav2_succeeded": sum(1 for leg in legs if leg["status"] == "succeeded"),
        "mission_s": _median([sum(leg["sim_s"] for leg in r["legs"]) for r in complete]),
        "mission_m": _median([sum(leg["path_m"] for leg in r["legs"]) for r in complete]),
        "min_clearance": min((leg["min_clearance_m"] for leg in legs), default=math.nan),
        "contacts": sum(leg["collisions"] for leg in legs),
        "recoveries": sum(leg["recoveries"] for leg in legs),
        "cm_stop_s": sum(leg["cm_stop_s"] for leg in legs),
        "cm_slow_s": sum(leg["cm_slow_s"] for leg in legs),
        "final_err_median": _median([leg["final_xy_err_m"] for leg in legs]),
        "rtf": _median(rtfs),
        "rtf_min": min(rtf_min, default=math.nan),
        "not_started": [r["run"] for r in c.runs if "error" in r],
        "start_failures": sum(len(r.get("start_failures", [])) for r in c.runs),
        "clean_runs": len(complete),
    }


def per_goal(c: Condition, goal: str) -> dict[str, Any]:
    legs = [leg for r in c.runs for leg in r.get("legs", []) if leg["goal"] == goal]
    ok = [leg for leg in legs if leg["success"]]
    return {
        "n": len(legs),
        "success": len(ok),
        "time": _median([leg["sim_s"] for leg in ok]),
        "path": _median([leg["path_m"] for leg in ok]),
        "clearance": min((leg["min_clearance_m"] for leg in legs), default=math.nan),
        "recoveries": sum(leg["recoveries"] for leg in legs),
        "failures": sorted({leg["status"] for leg in legs if not leg["success"]}),
    }


def time_base(c: Condition) -> dict[str, Any]:
    off: set[str] = set()
    unexplained: set[str] = set()
    ages: dict[str, float] = {}
    for r in c.runs:
        for row in r.get("use_sim_time", []):
            if row["use_sim_time"] is not True:
                off.add(row["node"])
                if "note" not in row:
                    unexplained.add(f"{row['node']} ({row['use_sim_time']})")
        for topic, a in r.get("stamp_age", {}).items():
            if a.get("n"):
                ages[topic] = max(ages.get(topic, 0.0), a["max_abs_s"])
    nodes = max((len(r.get("use_sim_time", [])) for r in c.runs), default=0)
    clock = [r["clock_delivery"] for r in c.runs if r.get("clock_delivery", {}).get("n")]
    power = [d["power"] for d in clock if d.get("power", {}).get("limit_min_w") is not None]
    return {
        "power_runs": len(power),
        "power_min_w": min((p["limit_min_w"] for p in power), default=math.nan),
        "power_low_s": sum(p["samples_limit_at_or_below_15w"] for p in power),
        "power_s": sum(p["n"] for p in power),
        "mhz_min": min((p["mhz_mean_min"] for p in power), default=math.nan),
        "nodes": nodes,
        "off": sorted(off),
        "unexplained": sorted(unexplained),
        "ages": ages,
        "clock_runs": len(clock),
        "max_gap_ms": max((d["max_gap_ms"] for d in clock), default=math.nan),
        "gaps_over_100ms": sum(d["gaps_over_ms"]["100"] for d in clock),
        "max_burst_ms": max((d["max_sim_ms_per_100ms_wall"] for d in clock), default=math.nan),
        "backwards": sum(d.get("backwards", 0) for d in clock),
    }


def can_counters(c: Condition) -> dict[str, Any]:
    drops = received = 0
    ecu_lines: list[str] = []
    for r in c.runs:
        inj = r.get("injector") or {}
        drops += int(inj.get("applied", {}).get("drop", 0))
        received += sum(int(v) for v in inj.get("received", {}).values())
        ecu_lines += r.get("ecu", [])
    stats = [ln for ln in ecu_lines if "steps=" in ln]

    def total(key: str) -> int:
        return sum(int(m.group(1)) for ln in stats if (m := re.search(rf"\b{key}=(\d+)", ln)))

    late = [float(m.group(1)) for ln in stats if (m := re.search(r"max_late_us=([\d.]+)", ln))]
    return {
        "frames": received,
        "dropped": drops,
        "ecu_runs": len(stats),
        "overruns": total("overruns"),
        "max_late_us": max(late, default=math.nan),
        "crc_err": total("crc_err"),
        "seq_err": total("seq_err"),
        "runs": [ecu_run(r) for r in c.runs],
    }


def ecu_run(r: dict[str, Any]) -> dict[str, Any]:
    """One run's ECU story from its state-change lines: when it was enabled (sim s) and
    which faults or e-stops followed."""
    enabled = None
    events = []
    for ln in r.get("ecu", []):
        m = re.search(r"t=([\d.]+) (\w+) -> (\w+) \(fault (\w+)\)", ln)
        if m is None:
            continue
        t, _, to, fault = m.groups()
        if to == "ENABLED" and enabled is None:
            enabled = float(t)
        elif to in ("FAULT", "ESTOP"):
            events.append(f"{to} {fault} at {float(t):.3f} s")
    return {"run": r["run"], "enabled_s": enabled, "events": events}


def render(
    conds: list[Condition],
    goals: list[str],
    meta: dict[str, Any],
    figure: str,
    report_notes: str = "",
) -> str:
    n_goals = len(goals)
    sums = [summarize(c, n_goals) for c in conds]
    out = [
        "# M6: navigation with CAN in the loop",
        "",
        "Same locked test goals (`amr_bench/config/nav_goals_test.yaml`, SHA-256 "
        f"`{(conds[0].meta.get('extra', {}).get('goals_sha256_locked') or '?')[:12]}…`) "
        "under each condition; every run starts a fresh simulation with the robot at the "
        "origin and drives the legs in order. Ground truth is the Gazebo model pose; "
        "obstacles are the world's SDF boxes. A leg **succeeds** when Nav2 reports "
        f"SUCCEEDED, the true final position is within {SUCCESS_XY_M} m of the goal and "
        "the footprint never touched an obstacle (fixed before the first test run).",
        "",
        "| Condition | Runs | Legs succeeded | Nav2 SUCCEEDED | Mission time, median (sim s) "
        "| Mission path, median (m) | Min clearance (m) | Contacts | Recoveries "
        "| Collision Monitor stop / slow (s) | RTF median (worst 5 s) |",
        "|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    for c, s in zip(conds, sums, strict=True):
        out.append(
            f"| {c.label} | {s['runs']} | {s['success']} / {s['planned']} | "
            f"{s['nav2_succeeded']} / {s['planned']} | {_f(s['mission_s'])} | "
            f"{_f(s['mission_m'], 2)} | {_f(s['min_clearance'], 2)} | {s['contacts']} | "
            f"{s['recoveries']} | {_f(s['cm_stop_s'])} / {_f(s['cm_slow_s'])} | "
            f"{_f(s['rtf'], 2)} ({_f(s['rtf_min'], 2)}) |"
        )
    notes = [
        f"{c.label}: runs {s['not_started']} never reached a ready Nav2 (their legs count "
        "as failed)."
        for c, s in zip(conds, sums, strict=True)
        if s["not_started"]
    ]
    notes += [
        f"{c.label}: {s['start_failures']} launch(es) stalled before Nav2 was ready and were "
        "relaunched (start-up failures, not navigation results; logs kept)."
        for c, s in zip(conds, sums, strict=True)
        if s["start_failures"]
    ]
    if notes:
        out += ["", *(f"- {n}" for n in notes)]

    out += [
        "",
        "Mission time and path: sum over the legs of a run, median over the runs in which "
        "every leg succeeded. Min clearance: smallest footprint-to-box distance over all legs.",
        "",
        "## Per goal",
        "",
        "Successes, median time (sim s) and path (m) of the successful legs, and the "
        "smallest clearance (m) over all legs.",
        "",
        "| Goal | " + " | ".join(c.label for c in conds) + " |",
        "|---|" + "---|" * len(conds),
    ]
    for g in goals:
        cells = []
        for c in conds:
            p = per_goal(c, g)
            cell = (
                f"{p['success']}/{p['n']} · {_f(p['time'])} s · {_f(p['path'], 2)} m · "
                f"{_f(p['clearance'], 2)} m"
            )
            if p["recoveries"]:
                cell += f" · {p['recoveries']} rec."
            if p["failures"]:
                cell += f" · {', '.join(p['failures'])}"
            cells.append(cell)
        out.append(f"| {g} | " + " | ".join(cells) + " |")

    out += [
        "",
        "## Simulation checks",
        "",
        "| Condition | Nodes checked | use_sim_time not true | Unexplained | "
        "Max abs(stamp − /clock) per topic (s) | /clock: longest gap (ms) | "
        "gaps > 100 ms | most sim time in 100 ms wall (ms) | "
        "Firmware power limit: min (W), s at ≤ 15 W | Mean CPU clock, min (MHz) |",
        "|---|---|---|---|---|---|---|---|---|---|",
    ]
    for c in conds:
        tb = time_base(c)
        ages = ", ".join(f"{t} {v:.3f}" for t, v in sorted(tb["ages"].items()))
        clock = (
            f"{_f(tb['max_gap_ms'], 0)} | {tb['gaps_over_100ms']} | {_f(tb['max_burst_ms'], 0)}"
            if tb["clock_runs"]
            else "– | – | –"
        )
        power = (
            f"{_f(tb['power_min_w'], 0)}, {tb['power_low_s']} of {tb['power_s']} s | "
            f"{_f(tb['mhz_min'], 0)}"
            if tb["power_runs"]
            else "not recorded | not recorded"
        )
        out.append(
            f"| {c.label} | {tb['nodes']} | {', '.join(tb['off']) or 'none'} | "
            f"{', '.join(tb['unexplained']) or 'none'} | {ages} | {clock} | {power} |"
        )
    out += [
        "",
        "Expected exceptions (recorded per node in the run files): `gz_ros2_control` only "
        "fetches the robot description; the two `bt_navigator_*_rclcpp_node` helpers are "
        "spun only while a behaviour tree runs, so they do not answer; `spawner_*` are "
        "short-lived CLI nodes; `amr_clock_probe` measures /clock against the wall clock.",
        "",
        "/clock columns: `amr_bench.clock_probe`, a process of its own subscribed to /clock, "
        "timing each message against CLOCK_MONOTONIC (worst over the runs). A long gap "
        "followed by a lot of sim time in a short wall time is a stall and a burst: every "
        "sim-time node stands still, then races to catch up.",
        "",
        "Power columns (sampled once a second by the same probe): the package power limit "
        "the laptop firmware sets (Intel RAPL over MMIO) and the mean clock of all CPUs. When "
        "the firmware lowers the limit to ~10 W, every core drops to ~400 MHz and Gazebo "
        "falls behind real time.",
    ]

    can = [(c, can_counters(c)) for c in conds if c.drive == "can"]
    if can:
        out += [
            "",
            "## CAN side",
            "",
            "| Condition | Frames through the injector | Dropped | ECU loop overruns "
            "| ECU max lateness (µs) | ECU CRC / sequence errors |",
            "|---|---|---|---|---|---|",
        ]
        for c, k in can:
            rate = k["dropped"] / k["frames"] * 100 if k["frames"] else math.nan
            out.append(
                f"| {c.label} | {k['frames']:,} | {k['dropped']:,} ({_f(rate, 2)} %) | "
                f"{k['overruns']} | {_f(k['max_late_us'])} | {k['crc_err']} / {k['seq_err']} |"
            )
        out += ["", "ECU state per run (times on the ECU clock, sim s):", ""]
        for c, k in can:
            runs = k["runs"]
            en = [x["enabled_s"] for x in runs if x["enabled_s"] is not None]
            bad = [x for x in runs if x["events"] or x["enabled_s"] is None]
            line = (
                f"- {c.label}: enabled in {len(en)} of {len(runs)} runs"
                + (f" (median at {statistics.median(en):.3f} s)" if en else "")
                + ("; no faults" if not bad else "")
            )
            out.append(line)
            for x in bad:
                what = "; ".join(x["events"]) or "never enabled"
                when = f"enabled at {x['enabled_s']:.3f} s, then " if x["enabled_s"] else ""
                out.append(f"  - run {x['run']}: {when}{what}")

    problems = [
        (c.label, r["run"], p) for c in conds for r in c.runs for p in r.get("launch_problems", [])
    ]
    shutdown = [
        (c.label, r["run"], p) for c in conds for r in c.runs for p in r.get("shutdown_crashes", [])
    ]
    out += ["", "## Process health", ""]
    if problems:
        out += [f"- {label}, run {k}: {p}" for label, k, p in problems]
    else:
        out.append("No process died while the robot was driving.")
    if shutdown:
        procs = sorted(
            {re.sub(r"-\d+$", "", p.split("[")[2].split("]")[0]) for _, _, p in shutdown}
        )
        out.append(
            f"At shutdown (after the runner's SIGINT), {len(shutdown)} abnormal exits: "
            f"{', '.join(procs)}. They happen after the measurement and do not affect it."
        )
    if report_notes.strip():
        out += ["", "## Notes", "", report_notes.strip()]
    out += [
        "",
        f"![Ground-truth paths]({figure})",
        "",
        "*Ground-truth paths of every run, one panel per condition, on the SLAM map; goals "
        "numbered in mission order.*",
        "",
        metadata.markdown_footer(meta),
        "",
    ]
    return "\n".join(out)


def read_track(path: Path) -> list[tuple[float, float]]:
    with path.open(encoding="utf-8") as f:
        return [(float(r["x"]), float(r["y"])) for r in csv.DictReader(f)]


def load_map(map_yaml: Path) -> tuple[Any, list[float]]:
    """The SLAM map as a gray shade image (walls dark gray, free space white, unknown light
    gray: recessive under paths) and its extent [x0, x1, y0, y1] in metres."""
    import numpy as np
    import yaml

    meta = yaml.safe_load(map_yaml.read_text(encoding="utf-8"))
    raw = (map_yaml.parent / meta["image"]).read_bytes()
    m = re.match(rb"P5\s+(?:#.*\n)?\s*(\d+)\s+(\d+)\s+(\d+)\s", raw)
    if m is None:
        raise ValueError(f"{meta['image']}: not a binary PGM")
    w, h, _ = (int(v) for v in m.groups())
    img = np.frombuffer(raw[m.end() :], dtype=np.uint8)[: w * h].reshape(h, w)
    res = float(meta["resolution"])
    ox, oy = float(meta["origin"][0]), float(meta["origin"][1])
    extent = [ox, ox + w * res, oy, oy + h * res]
    return np.where(img < 50, 0.55, np.where(img > 250, 1.0, 0.93)), extent


def figure(
    conds: list[Condition], goals_xy: list[tuple[str, float, float]], map_yaml: Path, path: Path
) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    from amr_bench.plots import AXIS, INK

    shade, extent = load_map(map_yaml)

    fig, axes = plt.subplots(1, len(conds), figsize=(4.6 * len(conds), 4.6), squeeze=False)
    for ax, c, color in zip(axes[0], conds, COLORS, strict=False):
        ax.imshow(shade, cmap="gray", vmin=0, vmax=1, extent=extent, origin="upper")
        for r in c.runs:
            track = c.path / f"run{r['run']}_track.csv"
            if track.exists():
                pts = read_track(track)
                ax.plot([p[0] for p in pts], [p[1] for p in pts], color=color, lw=1.2, alpha=0.8)
        for i, (_, gx, gy) in enumerate(goals_xy, start=1):
            ax.plot(gx, gy, "o", ms=8, mfc="white", mec=INK, mew=1.0)
            ax.annotate(str(i), (gx, gy), ha="center", va="center", fontsize=7, color=INK)
        ax.set_title(f"{c.label} ({len(c.runs)} runs)", color=INK, fontsize=10, loc="left")
        ax.set_xlim(-2.3, 14.3)
        ax.set_ylim(-5.3, 9.3)
        ax.set_aspect("equal")
        ax.tick_params(colors=AXIS, labelcolor="#666666", labelsize=8)
        for s in ax.spines.values():
            s.set_color(AXIS)
        ax.set_xlabel("x (m)", color="#666666", fontsize=8)
    axes[0][0].set_ylabel("y (m)", color="#666666", fontsize=8)
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("conditions", nargs="+", type=Path, help="nav_scenario --out folders")
    ap.add_argument("--out", type=Path, required=True, help="report path without suffix")
    ap.add_argument("--repo", type=Path, default=Path.cwd())
    ap.add_argument(
        "--notes", type=Path, default=None, help="markdown file shown under 'Notes' (committed)"
    )
    args = ap.parse_args(argv)

    conds = [load_condition(p) for p in args.conditions]
    goals = goal_names(conds)
    from amr_bench.nav_client import load_goals
    from amr_bench.nav_scenario import GOAL_SETS

    goal_file = GOAL_SETS.get(
        conds[0].meta.get("extra", {}).get("goals", "test"), GOAL_SETS["test"]
    )
    goals_xy = [(g.name, g.x, g.y) for g in load_goals(goal_file)]
    fig_path = args.out.parent / f"{args.out.name}_paths.png"
    figure(conds, goals_xy, args.repo / "ros2_ws/src/amr_navigation/maps/ward.yaml", fig_path)

    meta = metadata.collect(
        args.repo,
        ["python3", "-m", "amr_bench.nav_report", *(sys.argv[1:] if argv is None else argv)],
        configs=[goal_file, *([args.notes] if args.notes else [])],
        extra={
            "conditions": {
                metadata.repo_relative(c.path, args.repo): {
                    "label": c.label,
                    "measured_by": c.meta.get("command"),
                    "measured_at_commit": c.meta.get("git", {}).get("commit"),
                    "measured_dirty": c.meta.get("git", {}).get("dirty"),
                    "timestamp_utc": c.meta.get("timestamp_utc"),
                    "configs": c.meta.get("configs"),
                    "seed": c.meta.get("seed"),
                }
                for c in conds
            }
        },
    )
    notes = args.notes.read_text(encoding="utf-8") if args.notes else ""
    text = render(conds, goals, meta, fig_path.name, notes)
    args.out.with_suffix(".md").write_text(text, encoding="utf-8")
    metadata.write(meta, args.out.with_suffix(".meta.json"))
    print(text)
    return 0


if __name__ == "__main__":
    sys.exit(main())
