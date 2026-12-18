import math
from pathlib import Path

import pytest

from amr_bench.world_geom import (
    AMR_FOOTPRINT,
    Box,
    Footprint,
    clearance,
    load_boxes,
    polygon_distance,
    rect_corners,
)

WARD = Path(__file__).resolve().parents[2] / "amr_gazebo" / "worlds" / "ward.sdf"


def square(cx, cy, side=1.0, yaw=0.0):
    return rect_corners(cx, cy, yaw, side, side)


def test_polygon_distance_axis_aligned():
    assert polygon_distance(square(0, 0), square(3, 0)) == pytest.approx(2.0)
    assert polygon_distance(square(0, 0), square(3, 4)) == pytest.approx(math.hypot(2, 3))


def test_polygon_distance_touching_and_overlapping_is_zero():
    assert polygon_distance(square(0, 0), square(1, 0)) == 0.0
    assert polygon_distance(square(0, 0), square(0.5, 0.2)) == 0.0


def test_polygon_distance_rotated_corner():
    # A unit square turned 45 deg reaches sqrt(0.5) towards the other square.
    d = polygon_distance(square(0, 0), square(2.0 + math.sqrt(0.5), 0, yaw=math.pi / 4))
    assert d == pytest.approx(1.5)


def test_footprint_offset_and_yaw():
    fp = Footprint(-0.1, 0.5, 0.2)
    xs = sorted(round(px, 9) for px, _ in fp.at(0.0, 0.0, 0.0))
    assert xs[0] == pytest.approx(-0.1) and xs[-1] == pytest.approx(0.5)
    ys = sorted(round(py, 9) for _, py in fp.at(0.0, 0.0, math.pi / 2))
    assert ys[0] == pytest.approx(-0.1) and ys[-1] == pytest.approx(0.5)


def test_clearance_names_the_nearest_box():
    boxes = [Box("far", 10, 0, 0, 1, 1), Box("near", 2, 0, 0, 1, 1)]
    d, name = clearance(boxes, AMR_FOOTPRINT, 0.0, 0.0, 0.0)
    assert name == "near"
    assert d == pytest.approx(2 - 0.5 - 0.3)


def test_ward_world_loads_and_start_is_clear():
    boxes, skipped = load_boxes(WARD)
    assert skipped == []
    assert len(boxes) >= 15
    d, _ = clearance(boxes, AMR_FOOTPRINT, 0.0, 0.0, 0.0)
    # Corridor walls at y = +-1.15 (0.1 thick), half width 0.22: 1.15 - 0.05 - 0.22.
    assert d == pytest.approx(0.88)
