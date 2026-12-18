"""2D geometry of the Gazebo world for the M6 metrics: clearance between the robot's
footprint and the obstacles, from the SDF itself (ground truth, not the map).

Obstacles are the box collisions of static models, projected to the floor plane as
rotated rectangles. Ground planes and anything not a box are skipped (reported).
"""

from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass
from pathlib import Path

Point = tuple[float, float]


@dataclass(frozen=True)
class Box:
    name: str
    cx: float
    cy: float
    yaw: float
    sx: float
    sy: float

    def corners(self) -> list[Point]:
        return rect_corners(self.cx, self.cy, self.yaw, self.sx, self.sy)


def rect_corners(cx: float, cy: float, yaw: float, sx: float, sy: float) -> list[Point]:
    c, s = math.cos(yaw), math.sin(yaw)
    hx, hy = sx / 2.0, sy / 2.0
    return [
        (cx + c * x - s * y, cy + s * x + c * y)
        for x, y in ((hx, hy), (-hx, hy), (-hx, -hy), (hx, -hy))
    ]


def _floats(text: str | None, n: int) -> list[float]:
    vals = [float(v) for v in (text or "").split()]
    return (vals + [0.0] * n)[:n]


def _compose(a: list[float], b: list[float]) -> list[float]:
    """Planar part of pose a * pose b (x, y, yaw); roll and pitch are assumed zero."""
    c, s = math.cos(a[5]), math.sin(a[5])
    return [a[0] + c * b[0] - s * b[1], a[1] + s * b[0] + c * b[1], 0.0, 0.0, 0.0, a[5] + b[5]]


def load_boxes(sdf: Path) -> tuple[list[Box], list[str]]:
    """Box obstacles of the world's static models, and the names of skipped collisions."""
    root = ET.parse(sdf).getroot()
    boxes: list[Box] = []
    skipped: list[str] = []
    for model in root.iter("model"):
        if (model.findtext("static") or "").strip() != "true":
            continue
        mpose = _floats(model.findtext("pose"), 6)
        for link in model.findall("link"):
            lpose = _compose(mpose, _floats(link.findtext("pose"), 6))
            for col in link.findall("collision"):
                name = f"{model.get('name')}/{col.get('name')}"
                size = col.find("geometry/box/size")
                if size is None:
                    if col.find("geometry/plane") is None:
                        skipped.append(name)
                    continue
                p = _compose(lpose, _floats(col.findtext("pose"), 6))
                sx, sy, _ = _floats(size.text, 3)
                boxes.append(Box(name, p[0], p[1], p[5], sx, sy))
    return boxes, skipped


def _cross(o: Point, a: Point, b: Point) -> float:
    return (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0])


def _point_segment(p: Point, a: Point, b: Point) -> float:
    dx, dy = b[0] - a[0], b[1] - a[1]
    len2 = dx * dx + dy * dy
    t = 0.0 if len2 == 0.0 else max(0.0, min(1.0, ((p[0] - a[0]) * dx + (p[1] - a[1]) * dy) / len2))
    return math.hypot(p[0] - (a[0] + t * dx), p[1] - (a[1] + t * dy))


def _overlap(p: list[Point], q: list[Point]) -> bool:
    """Separating-axis test for two convex polygons (touching counts as overlap)."""
    for poly in (p, q):
        for i in range(len(poly)):
            a, b = poly[i], poly[(i + 1) % len(poly)]
            nx, ny = a[1] - b[1], b[0] - a[0]
            pp = [nx * x + ny * y for x, y in p]
            qq = [nx * x + ny * y for x, y in q]
            if max(pp) < min(qq) or max(qq) < min(pp):
                return False
    return True


def polygon_distance(p: list[Point], q: list[Point]) -> float:
    """Distance between two convex polygons; 0 when they touch or overlap."""
    if _overlap(p, q):
        return 0.0
    best = math.inf
    for a_poly, b_poly in ((p, q), (q, p)):
        for v in a_poly:
            for i in range(len(b_poly)):
                best = min(best, _point_segment(v, b_poly[i], b_poly[(i + 1) % len(b_poly)]))
    return best


@dataclass(frozen=True)
class Footprint:
    """Rectangle in the robot frame: x forward from x_min to x_max, y from -half_width."""

    x_min: float
    x_max: float
    half_width: float

    def at(self, x: float, y: float, yaw: float) -> list[Point]:
        cx_local = (self.x_min + self.x_max) / 2.0
        c, s = math.cos(yaw), math.sin(yaw)
        return rect_corners(
            x + c * cx_local, y + s * cx_local, yaw, self.x_max - self.x_min, 2 * self.half_width
        )


# The chassis, 0.60 x 0.44 m centred on base_footprint (amr_properties.xacro).
AMR_FOOTPRINT = Footprint(-0.30, 0.30, 0.22)


def clearance(boxes: list[Box], fp: Footprint, x: float, y: float, yaw: float) -> tuple[float, str]:
    """Smallest distance from the footprint at (x, y, yaw) to any box, and that box."""
    poly = fp.at(x, y, yaw)
    best, name = math.inf, ""
    for b in boxes:
        # Cheap reject: centre distance minus both circumradii.
        reach = math.hypot(b.sx, b.sy) / 2.0 + math.hypot(max(-fp.x_min, fp.x_max), fp.half_width)
        if math.hypot(b.cx - x, b.cy - y) - reach > best:
            continue
        d = polygon_distance(poly, b.corners())
        if d < best:
            best, name = d, b.name
    return best, name
