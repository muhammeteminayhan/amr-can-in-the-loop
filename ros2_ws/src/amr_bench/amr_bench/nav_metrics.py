"""M6 navigation metrics from ground truth (pure functions; the ROS side is nav_scenario).

Per leg, from the Gazebo model pose (/ground_truth/odom, 50 Hz, sim time):
  path length, minimum footprint clearance to the SDF boxes, collision episodes
  (footprint touching or overlapping a box), final position and heading error.
Success (fixed before the first test run): Nav2 reports SUCCEEDED, the true final
position is within SUCCESS_XY_M of the goal and the leg had no collision.
"""

from __future__ import annotations

import itertools
import math
from collections.abc import Sequence
from dataclasses import asdict, dataclass

from amr_bench.world_geom import AMR_FOOTPRINT, Box, Footprint, clearance

SUCCESS_XY_M = 0.35  # goal checker tolerance 0.25 m + 0.10 m for localization error
COLLISION_M = 0.0  # clearance at or below this counts as contact

Pose = tuple[float, float, float, float]  # t_sim, x, y, yaw


@dataclass
class LegMetrics:
    goal: str
    status: str  # Nav2 result: succeeded / aborted / canceled / rejected / timeout
    success: bool
    sim_s: float
    wall_s: float
    path_m: float
    min_clearance_m: float
    nearest: str
    collisions: int  # episodes of contact
    contact_s: float
    recoveries: int
    final_xy_err_m: float
    final_yaw_err_rad: float
    cm_stop_s: float  # time the Collision Monitor held the robot (input moving, output 0)
    cm_slow_s: float  # time it scaled the command down

    def row(self) -> dict:
        return asdict(self)


def path_length(poses: Sequence[Pose]) -> float:
    return sum(math.hypot(b[1] - a[1], b[2] - a[2]) for a, b in itertools.pairwise(poses))


def wrap(a: float) -> float:
    return (a + math.pi) % (2 * math.pi) - math.pi


def clearance_track(
    poses: Sequence[Pose], boxes: list[Box], fp: Footprint = AMR_FOOTPRINT
) -> tuple[float, str, int, float]:
    """Minimum clearance, nearest box, number of contact episodes and contact time."""
    best, nearest = math.inf, ""
    episodes, contact_s, in_contact = 0, 0.0, False
    prev_t = None
    for t, x, y, yaw in poses:
        d, name = clearance(boxes, fp, x, y, yaw)
        if d < best:
            best, nearest = d, name
        touching = d <= COLLISION_M
        if in_contact and prev_t is not None:  # each sample holds until the next one
            contact_s += t - prev_t
        if touching and not in_contact:
            episodes += 1
        in_contact = touching
        prev_t = t
    return best, nearest, episodes, contact_s


def cm_activity(samples: Sequence[tuple[float, float, float]]) -> tuple[float, float]:
    """Time the Collision Monitor stopped / slowed the robot, from (t, |v_in|, |v_out|)
    samples taken at each output message; each sample holds until the next one."""
    stop_s = slow_s = 0.0
    for (t0, vin, vout), (t1, _, _) in itertools.pairwise(samples):
        dt = t1 - t0
        if vin < 0.01:
            continue
        if vout < 1e-3:
            stop_s += dt
        elif vout < 0.9 * vin:
            slow_s += dt
    return stop_s, slow_s


def leg_metrics(
    goal_name: str,
    goal_xy_yaw: tuple[float, float, float],
    status: str,
    sim_s: float,
    wall_s: float,
    recoveries: int,
    poses: Sequence[Pose],
    boxes: list[Box],
    cm_samples: Sequence[tuple[float, float, float]] = (),
) -> LegMetrics:
    gx, gy, gyaw = goal_xy_yaw
    if poses:
        _, fx, fy, fyaw = poses[-1]
        xy_err = math.hypot(fx - gx, fy - gy)
        yaw_err = abs(wrap(fyaw - gyaw))
        dmin, nearest, episodes, contact_s = clearance_track(poses, boxes)
    else:
        xy_err = yaw_err = math.nan
        dmin, nearest, episodes, contact_s = math.nan, "", 0, 0.0
    stop_s, slow_s = cm_activity(cm_samples)
    success = status == "succeeded" and xy_err <= SUCCESS_XY_M and episodes == 0
    return LegMetrics(
        goal=goal_name,
        status=status,
        success=success,
        sim_s=sim_s,
        wall_s=wall_s,
        path_m=path_length(poses),
        min_clearance_m=dmin,
        nearest=nearest,
        collisions=episodes,
        contact_s=contact_s,
        recoveries=recoveries,
        final_xy_err_m=xy_err,
        final_yaw_err_rad=yaw_err,
        cm_stop_s=stop_s,
        cm_slow_s=slow_s,
    )


def rtf(clock: Sequence[tuple[float, float]], window_s: float = 5.0) -> dict[str, float]:
    """Real-time factor from (wall_s, sim_s) pairs: overall, and min / max over windows
    of `window_s` wall seconds."""
    if len(clock) < 2:
        return {"overall": math.nan, "min_window": math.nan, "max_window": math.nan}
    (w0, s0), (w1, s1) = clock[0], clock[-1]
    overall = (s1 - s0) / (w1 - w0) if w1 > w0 else math.nan
    windows: list[float] = []
    start = 0
    for i in range(1, len(clock)):
        if clock[i][0] - clock[start][0] >= window_s:
            dw = clock[i][0] - clock[start][0]
            windows.append((clock[i][1] - clock[start][1]) / dw)
            start = i
    return {
        "overall": overall,
        "min_window": min(windows) if windows else math.nan,
        "max_window": max(windows) if windows else math.nan,
    }
