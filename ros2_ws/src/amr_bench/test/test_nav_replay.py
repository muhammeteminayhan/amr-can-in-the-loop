"""nav_replay: frame sampling, goal sequencing from the track, and a small GIF end to end."""

from pathlib import Path

import pytest

from amr_bench import nav_replay
from amr_bench.nav_replay import Pose

REPO = Path(__file__).resolve().parents[4]


def straight(n: int, dt: float = 0.02, v: float = 0.5) -> list[Pose]:
    return [Pose(k * dt, k * dt * v, 0.0, 0.0) for k in range(n)]


def test_frames_step_in_sim_time_and_end_on_the_last_pose():
    track = straight(101)  # t = 0 .. 2.0 s
    idx = nav_replay.frames(track, 0.5)
    assert [track[i].t for i in idx] == pytest.approx([0.0, 0.5, 1.0, 1.5, 2.0])
    track = straight(103)  # 2.04 s: the last pose is added
    assert nav_replay.frames(track, 0.5)[-1] == 102
    assert nav_replay.frames([], 0.5) == []


def test_targets_advance_only_in_order():
    # Passes near goal 2 before goal 1: goal 2 must not count until goal 1 was reached.
    pts = [(0.0, 0.0), (2.0, 0.0), (1.0, 0.0), (2.0, 0.0), (3.0, 0.0)]
    track = [Pose(float(k), x, y, 0.0) for k, (x, y) in enumerate(pts)]
    goals = [(1.0, 0.0), (2.0, 0.0)]
    assert nav_replay.targets(track, goals, 0.35) == [0, 0, 1, 2, 2]


def test_main_writes_a_gif(tmp_path: Path):
    track = tmp_path / "run0_track.csv"
    rows = ["t_sim,x,y,yaw"] + [f"{k * 0.02:.3f},{k * 0.01:.4f},0.0,0.0" for k in range(200)]
    track.write_text("\n".join(rows) + "\n", encoding="utf-8")
    out = tmp_path / "demo.gif"
    args = [str(track), "--out", str(out), "--repo", str(REPO), "--speedup", "1", "--fps", "5"]
    assert nav_replay.main(args) == 0
    data = out.read_bytes()
    assert data[:6] in (b"GIF87a", b"GIF89a")
