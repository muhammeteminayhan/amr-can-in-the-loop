"""Top-down replay of one recorded navigation run as an animated GIF (the headless demo).

    python3 -m amr_bench.nav_replay results/raw/m6/can/run1_track.csv --out docs/demo.gif \\
        --title "can mode: Nav2 -> CAN -> ECU -> motor model -> Gazebo"

Draws the SLAM map, the locked test goals, the robot's footprint at Gazebo's ground-truth
pose (the track CSV nav_scenario writes at 50 Hz sim time) and the path so far. A replay of
recorded data, not a screen capture: Gazebo runs headless in every measurement. The goal
being driven to is worked out from the track: the next goal in order, once the robot has
come within SUCCESS_XY_M of the one before.
"""

from __future__ import annotations

import argparse
import bisect
import csv
import math
import sys
from dataclasses import dataclass
from pathlib import Path

from amr_bench.nav_metrics import SUCCESS_XY_M
from amr_bench.world_geom import AMR_FOOTPRINT


@dataclass(frozen=True)
class Pose:
    t: float
    x: float
    y: float
    yaw: float


def read_track(path: Path) -> list[Pose]:
    with path.open(encoding="utf-8") as f:
        return [
            Pose(float(r["t_sim"]), float(r["x"]), float(r["y"]), float(r["yaw"]))
            for r in csv.DictReader(f)
        ]


def frames(track: list[Pose], dt: float) -> list[int]:
    """Indices into `track` of the last sample at or before t0, t0 + dt, ... (sim time)."""
    if not track:
        return []
    ts = [p.t for p in track]
    out, t = [], ts[0]
    while t <= ts[-1] + 1e-9:
        out.append(bisect.bisect_right(ts, t + 1e-9) - 1)
        t += dt
    if out[-1] != len(track) - 1:
        out.append(len(track) - 1)  # always end on the last pose
    return out


def targets(track: list[Pose], goals: list[tuple[float, float]], reach_m: float) -> list[int]:
    """Per sample: index of the goal being driven to (len(goals) once all were reached)."""
    out, k = [], 0
    for p in track:
        if k < len(goals) and math.hypot(p.x - goals[k][0], p.y - goals[k][1]) <= reach_m:
            k += 1
        out.append(k)
    return out


def render(
    track: list[Pose],
    goals: list[tuple[str, float, float]],
    map_yaml: Path,
    out: Path,
    title: str,
    speedup: float,
    fps: float,
) -> int:
    """Writes the GIF; returns the number of frames."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    from matplotlib.animation import FuncAnimation, PillowWriter
    from matplotlib.patches import Polygon

    from amr_bench.nav_report import load_map
    from amr_bench.plots import AXIS, BLUE, INK, INK_2

    shade, extent = load_map(map_yaml)
    idx = frames(track, speedup / fps)
    tgt = targets(track, [(g[1], g[2]) for g in goals], SUCCESS_XY_M)

    fig, ax = plt.subplots(figsize=(5.2, 4.6), dpi=80)
    ax.imshow(shade, cmap="gray", vmin=0, vmax=1, extent=extent, origin="upper")
    rings = []
    for i, (_, gx, gy) in enumerate(goals, start=1):
        (ring,) = ax.plot(gx, gy, "o", ms=9, mfc="white", mec=INK, mew=1.0)
        ax.annotate(str(i), (gx, gy), ha="center", va="center", fontsize=7, color=INK)
        rings.append(ring)
    (trail,) = ax.plot([], [], color=BLUE, lw=1.4)
    body = Polygon(AMR_FOOTPRINT.at(0.0, 0.0, 0.0), closed=True, fc=BLUE, ec=INK, lw=0.8)
    ax.add_patch(body)
    (nose,) = ax.plot([], [], color="white", lw=1.4)
    clock = ax.text(0.02, 0.97, "", transform=ax.transAxes, va="top", fontsize=8, color=INK)
    ax.set_title(title, color=INK, fontsize=9, loc="left")
    ax.set_xlim(-2.3, 14.3)
    ax.set_ylim(-5.3, 9.3)
    ax.set_aspect("equal")
    ax.tick_params(colors=AXIS, labelcolor=INK_2, labelsize=7)
    for s in ax.spines.values():
        s.set_color(AXIS)
    fig.tight_layout()

    def draw(n: int) -> list:
        i = idx[n]
        p = track[i]
        trail.set_data([q.x for q in track[: i + 1]], [q.y for q in track[: i + 1]])
        body.set_xy(AMR_FOOTPRINT.at(p.x, p.y, p.yaw))
        nose.set_data([p.x, p.x + 0.25 * math.cos(p.yaw)], [p.y, p.y + 0.25 * math.sin(p.yaw)])
        for k, ring in enumerate(rings):
            # Reached: filled gray; current target: thick ring; later goals: plain.
            ring.set_markerfacecolor("#c2c2c2" if k < tgt[i] else "white")
            ring.set_markeredgewidth(2.2 if k == tgt[i] else 1.0)
        leg = goals[tgt[i]][0] if tgt[i] < len(goals) else "done"
        clock.set_text(f"sim t = {p.t - track[0].t:5.1f} s  (x{speedup:g})   goal: {leg}")
        return [trail, body, nose, clock, *rings]

    anim = FuncAnimation(fig, draw, frames=len(idx), blit=False)
    out.parent.mkdir(parents=True, exist_ok=True)
    anim.save(out, writer=PillowWriter(fps=fps))
    plt.close(fig)
    return len(idx)


def main(argv: list[str] | None = None) -> int:
    from amr_bench.nav_client import load_goals

    repo_default = Path.cwd()
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("track", type=Path, help="runK_track.csv from nav_scenario")
    ap.add_argument("--out", type=Path, required=True, help="GIF path")
    ap.add_argument("--title", default="")
    ap.add_argument("--speedup", type=float, default=12.0, help="sim seconds per GIF second")
    ap.add_argument("--fps", type=float, default=8.0)
    ap.add_argument("--repo", type=Path, default=repo_default)
    ap.add_argument(
        "--goals",
        type=Path,
        default=None,
        help="goal file (default: the locked test goals)",
    )
    args = ap.parse_args(argv)
    goal_file = args.goals or args.repo / "ros2_ws/src/amr_bench/config/nav_goals_test.yaml"
    goals = [(g.name, g.x, g.y) for g in load_goals(goal_file)]
    track = read_track(args.track)
    n = render(
        track,
        goals,
        args.repo / "ros2_ws/src/amr_navigation/maps/ward.yaml",
        args.out,
        args.title,
        args.speedup,
        args.fps,
    )
    size = args.out.stat().st_size / 1e6
    print(f"nav_replay: {args.out} ({n} frames, {size:.2f} MB)")
    return 0


if __name__ == "__main__":
    sys.exit(main())
