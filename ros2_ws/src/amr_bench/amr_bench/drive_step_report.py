"""M6 drive-chain step-response report from drive_step folders.

    python3 -m amr_bench.drive_step_report results/raw/m6_step/{gz,can,can5} \\
        --out results/m6_step

Writes <out>.md (per edge type and condition: time from the controller's input to
10/50/90 % of the step in the true and the measured velocity, steady state), the
figure <out>.png and <out>.meta.json. Every number is read from the run files.
"""

from __future__ import annotations

import argparse
import csv
import json
import sys
from pathlib import Path
from typing import Any

from amr_bench import metadata
from amr_bench.nav_report import COLORS, Condition, _f, _median, load_condition

KINDS = (
    ("v start", "forward start, 0 → 0.3 m/s"),
    ("v stop", "forward stop, 0.3 → 0 m/s"),
    ("w start", "turn start, 0 → ±0.8 rad/s"),
    ("w stop", "turn stop, ±0.8 → 0 rad/s"),
)
CONTROLLERS = "ros2_ws/src/amr_bringup/config/controllers.yaml"


def accel_limits(controllers_yaml: Path) -> dict[str, float]:
    """The diff-drive controller's acceleration limits (m/s^2, rad/s^2)."""
    import yaml

    p = yaml.safe_load(controllers_yaml.read_text(encoding="utf-8"))
    p = p["diff_drive_controller"]["ros__parameters"]
    return {
        "v start": float(p["linear.x.max_acceleration"]),
        "v stop": abs(float(p["linear.x.min_acceleration"])),
        "w start": float(p["angular.z.max_acceleration"]),
        "w stop": abs(float(p["angular.z.min_acceleration"])),
    }


def limit_only_s(kind: str, step: float, limits: dict[str, float], level: float) -> float:
    """When a ramp at the acceleration limit alone reaches `level` of the step."""
    return level * abs(step) / limits[kind]


def edges(c: Condition, kind: str) -> list[dict[str, Any]]:
    return [e for r in c.runs for e in r.get("edges", []) if e["kind"] == kind]


def summarize(c: Condition, kind: str) -> dict[str, Any]:
    es = edges(c, kind)
    ok = [e for e in es if e["t_cmd"] is not None]

    def ms(key: str, lv: str) -> float:
        return 1000.0 * _median([e[key][lv] for e in ok if e[key].get(lv) is not None])

    def pct(xs: list[float]) -> float:
        return 100.0 * _median(xs)

    return {
        "n": len(ok),
        "missing": len(es) - len(ok),
        "chain_ms": 1000.0 * _median([e["t_cmd"] - e["t_sched"] for e in ok]),
        "true_ms": {lv: ms("true_s", lv) for lv in ("0.1", "0.5", "0.9")},
        "true_t90_max_ms": 1000.0
        * max((e["true_s"]["0.9"] for e in ok if e["true_s"].get("0.9") is not None), default=0),
        "odom50_ms": ms("odom_s", "0.5"),
        "steady_err_pct": pct(
            [
                (e["steady_mean"] - e["end"]) / (e["end"] - e["start"])
                for e in ok
                if e["steady_mean"] is not None
            ]
        ),
        "steady_std_pct": pct(
            [
                e["steady_std"] / abs(e["end"] - e["start"])
                for e in ok
                if e["steady_std"] is not None
            ]
        ),
        "overshoot_pct": pct([e["overshoot"] for e in ok if e["overshoot"] is not None]),
    }


def health(c: Condition) -> list[str]:
    out = []
    for r in c.runs:
        bits = [f"run {r['run']}"]
        if r.get("error"):
            bits.append(f"error: {r['error']}")
        if r.get("launch_problems"):
            bits.append(f"{len(r['launch_problems'])} process(es) died during the run")
        ecu_end = [s for s in r.get("ecu", []) if "steps=" in s]
        if ecu_end:
            fields = dict(p.split("=", 1) for p in ecu_end[-1].split() if "=" in p)
            bits.append(
                f"ECU state {fields.get('state')} fault {fields.get('fault')}, "
                f"seq_err {fields.get('seq_err')}, overruns {fields.get('overruns')}"
            )
        inj = r.get("injector")
        if inj:
            bits.append(f"injector dropped {inj.get('applied', {}).get('drop', 0)} frames")
        out.append(", ".join(bits))
    return out


def render(
    conds: list[Condition], limits: dict[str, float], figure_name: str, meta: dict[str, Any]
) -> str:
    lines = [
        "# M6 drive-chain step response",
        "",
        "Speed steps on `/teleop_vel` (twist_mux's priority input) with Nav2 idle, so each "
        "step passes the Collision Monitor, the safety supervisor (50 Hz) and the diff-drive "
        "controller (100 Hz, acceleration limits) into the drive. Times are sim seconds from "
        "the moment the step reached the controller's input. *True* is Gazebo's ground-truth "
        "velocity (from 50 Hz poses); *measured* is the controller's odometry, the velocity "
        "the host (and the EKF) sees. *Limit only* is a ramp at the controller's acceleration "
        "limit with nothing behind it.",
        "",
        "| Edge | Condition | n | 10 % (ms) | 50 % (ms) | 90 % (ms) | 90 % worst (ms) "
        "| measured 50 % (ms) | steady error (% of step) | steady spread (% of step) "
        "| overshoot (%) |",
        "|---|---|---|---|---|---|---|---|---|---|---|",
    ]
    steps = {"v start": 0.3, "v stop": 0.3, "w start": 0.8, "w stop": 0.8}
    for kind, title in KINDS:
        ref = [limit_only_s(kind, steps[kind], limits, lv) * 1000 for lv in (0.1, 0.5, 0.9)]
        lines.append(
            f"| {title} | limit only | – | {ref[0]:.0f} | {ref[1]:.0f} | {ref[2]:.0f} "
            "| – | – | – | – | – |"
        )
        for c in conds:
            s = summarize(c, kind)
            t = s["true_ms"]
            miss = f" ({s['missing']} lost)" if s["missing"] else ""
            lines.append(
                f"| | {c.label} | {s['n']}{miss} | {_f(t['0.1'], 0)} | {_f(t['0.5'], 0)} "
                f"| {_f(t['0.9'], 0)} | {_f(s['true_t90_max_ms'], 0)} | {_f(s['odom50_ms'], 0)} "
                f"| {_f(s['steady_err_pct'], 1)} | {_f(s['steady_std_pct'], 1)} "
                f"| {_f(s['overshoot_pct'], 1)} |"
            )
    lines += [
        "",
        "Medians over all edges of a type (both turn directions pooled). Steady state: the "
        "last second of each hold; a negative error falls short of the target. The runner's "
        "command reached the controller's input after a median of "
        + ", ".join(f"{_f(summarize(c, 'v start')['chain_ms'], 0)} ms ({c.label})" for c in conds)
        + " (twist_mux, Collision Monitor, safety supervisor; the same nodes in every "
        "condition).",
        "",
        f"![Normalised step responses]({figure_name})",
        "",
        "## Process health",
        "",
    ]
    for c in conds:
        lines += [f"- **{c.label}**: " + "; ".join(health(c))]
    lines += ["", "## Provenance", ""]
    for c in conds:
        lines.append(f"- {c.label}: {metadata.markdown_footer(c.meta)}")
    lines += ["", metadata.markdown_footer(meta), ""]
    return "\n".join(lines)


def read_series(path: Path) -> list[tuple[float, float, float]]:
    with path.open(encoding="utf-8") as f:
        rows = list(csv.reader(f))[1:]
    return [(float(t), float(a), float(b)) for t, a, b in rows]


def figure(conds: list[Condition], limits: dict[str, float], path: Path) -> None:
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np

    from amr_bench.plots import AXIS, INK

    grid = np.arange(-0.05, 0.6001, 0.005)
    panels = [k for k in KINDS if k[0] != "w stop"]
    steps = {"v start": 0.3, "v stop": 0.3, "w start": 0.8}
    fig, axes = plt.subplots(1, len(panels), figsize=(4.4 * len(panels), 3.6), squeeze=False)
    for ax, (kind, title) in zip(axes[0], panels, strict=True):
        ramp = np.clip(grid * limits[kind] / steps[kind], 0.0, 1.0)
        ax.plot(grid, ramp, color="#888888", lw=1.2, ls="--", label="acceleration limit only")
        for c, color in zip(conds, COLORS, strict=False):
            curves = []
            for r in c.runs:
                truth_csv = c.path / f"run{r['run']}_truth.csv"
                if not truth_csv.exists():
                    continue
                ser = read_series(truth_csv)
                i = 1 if kind.startswith("v") else 2
                ts = np.array([s[0] for s in ser])
                for e in r.get("edges", []):
                    if e["kind"] != kind or e["t_cmd"] is None:
                        continue
                    vals = np.array([s[i] for s in ser])
                    frac = (vals - e["start"]) / (e["end"] - e["start"])
                    y = np.interp(grid + e["t_cmd"], ts, frac)
                    curves.append(y)
                    ax.plot(grid, y, color=color, lw=0.6, alpha=0.25)
            if curves:
                med = np.median(np.array(curves), axis=0)
                ax.plot(grid, med, color=color, lw=2.0, label=f"{c.label} (n={len(curves)})")
        ax.axvline(0.0, color=AXIS, lw=0.8)
        ax.set_title(title, color=INK, fontsize=10, loc="left")
        ax.set_xlim(grid[0], grid[-1])
        ax.set_ylim(-0.1, 1.15)
        ax.grid(color="#eeeeee", lw=0.6)
        ax.tick_params(colors=AXIS, labelcolor="#666666", labelsize=8)
        for s in ax.spines.values():
            s.set_color(AXIS)
        ax.set_xlabel("s after the command reached the controller", color="#666666", fontsize=8)
    axes[0][0].set_ylabel("true velocity, fraction of the step", color="#666666", fontsize=8)
    axes[0][0].legend(fontsize=7, frameon=False, loc="lower right")
    fig.tight_layout()
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=110)
    plt.close(fig)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("conditions", nargs="+", type=Path, help="drive_step --out folders")
    ap.add_argument("--out", type=Path, required=True, help="report path without suffix")
    ap.add_argument("--repo", type=Path, default=Path.cwd())
    args = ap.parse_args(argv)
    conds = [load_condition(p) for p in args.conditions]
    controllers = args.repo / CONTROLLERS
    limits = accel_limits(controllers)
    fig_path = args.out.parent / f"{args.out.name}.png"
    figure(conds, limits, fig_path)
    meta = metadata.collect(
        args.repo,
        ["python3", "-m", "amr_bench.drive_step_report", *(sys.argv[1:] if argv is None else argv)],
        configs=[controllers],
        extra={
            "conditions": {
                metadata.repo_relative(c.path, args.repo): {
                    "label": c.label,
                    "measured_by": c.meta.get("command"),
                    "measured_at_commit": c.meta.get("git", {}).get("commit"),
                    "summary": {k: summarize(c, k) for k, _ in KINDS},
                }
                for c in conds
            }
        },
    )
    md = render(conds, limits, fig_path.name, meta)
    args.out.parent.mkdir(parents=True, exist_ok=True)
    args.out.with_suffix(".md").write_text(md, encoding="utf-8")
    metadata.write(meta, args.out.parent / f"{args.out.name}.meta.json")
    print(json.dumps({c.label: summarize(c, "v start")["true_ms"] for c in conds}))
    return 0


if __name__ == "__main__":
    sys.exit(main())
