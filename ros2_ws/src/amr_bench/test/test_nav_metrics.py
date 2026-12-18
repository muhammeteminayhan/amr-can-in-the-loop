import math

import pytest

from amr_bench.nav_metrics import (
    SUCCESS_XY_M,
    clearance_track,
    cm_activity,
    leg_metrics,
    path_length,
    rtf,
    wrap,
)
from amr_bench.world_geom import Box

WALL = [Box("wall", 0.0, 1.0, 0.0, 10.0, 0.1)]  # y 0.95 .. 1.05


def straight(n=11, y=0.0, dt=0.1):
    return [(i * dt, i * 0.1, y, 0.0) for i in range(n)]


def test_path_length_and_wrap():
    assert path_length(straight()) == pytest.approx(1.0)
    assert path_length([]) == 0.0
    assert wrap(3 * math.pi / 2) == pytest.approx(-math.pi / 2)


def test_clearance_track_counts_contact_episodes():
    # Footprint half width 0.22: contact when y >= 0.95 - 0.22 = 0.73.
    ys = [0.0, 0.5, 0.8, 0.8, 0.5, 0.75, 0.0]
    poses = [(i * 0.1, 0.0, y, 0.0) for i, y in enumerate(ys)]
    dmin, name, episodes, contact_s = clearance_track(poses, WALL)
    assert name == "wall"
    assert dmin == 0.0
    assert episodes == 2
    assert contact_s == pytest.approx(0.3)  # each contact sample holds 0.1 s until the next


def test_cm_activity():
    samples = [(0.0, 0.5, 0.5), (1.0, 0.5, 0.0), (1.5, 0.5, 0.2), (2.5, 0.0, 0.0), (3.0, 0.0, 0.0)]
    stop_s, slow_s = cm_activity(samples)
    assert stop_s == pytest.approx(0.5)
    assert slow_s == pytest.approx(1.0)


def test_leg_success_needs_nav2_truth_and_no_contact():
    poses = straight()
    ok = leg_metrics("g", (1.0, 0.0, 0.0), "succeeded", 1.0, 1.1, 0, poses, WALL)
    assert ok.success and ok.final_xy_err_m == pytest.approx(0.0)
    assert ok.min_clearance_m == pytest.approx(0.95 - 0.22)
    far = leg_metrics("g", (1.0 + SUCCESS_XY_M + 0.01, 0.0, 0.0), "succeeded", 1, 1, 0, poses, WALL)
    assert not far.success
    aborted = leg_metrics("g", (1.0, 0.0, 0.0), "aborted", 1, 1, 0, poses, WALL)
    assert not aborted.success
    bump = leg_metrics("g", (1.0, 0.8, 0.0), "succeeded", 1, 1, 0, straight(y=0.8), WALL)
    assert not bump.success and bump.collisions == 1


def test_leg_without_poses():
    m = leg_metrics("g", (1.0, 0.0, 0.0), "rejected", 0, 0, 0, [], WALL)
    assert not m.success and math.isnan(m.final_xy_err_m)


def test_rtf_overall_and_windows():
    # 20 s wall: the first 10 s at RTF 1.0, the last 10 s at 0.5.
    clock = [(w * 0.5, w * 0.5 if w <= 20 else 10 + (w - 20) * 0.25) for w in range(41)]
    r = rtf(clock, window_s=5.0)
    assert r["overall"] == pytest.approx(0.75)
    assert r["min_window"] == pytest.approx(0.5)
    assert r["max_window"] == pytest.approx(1.0)
    assert math.isnan(rtf([(0.0, 0.0)])["overall"])
