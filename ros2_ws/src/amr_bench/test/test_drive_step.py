import math

import pytest

from amr_bench.drive_step import CYCLE, LEAD_S, body_rates, crossing, edge_metrics, holds


def test_holds_cover_the_cycles_and_end_with_zero():
    h = holds(2)
    assert h[0] == (0.0, 0.0, 0.0)
    assert h[1] == (LEAD_S, 0.3, 0.0)
    assert len(h) == 2 + 2 * len(CYCLE)
    assert h[-1][0] == pytest.approx(LEAD_S + 2 * sum(c[0] for c in CYCLE))
    assert h[-1][1:] == (0.0, 0.0)


def test_body_rates_straight_line_and_turn_in_place():
    line = [
        (0.02 * i, 0.3 * 0.02 * i * math.cos(0.5), 0.3 * 0.02 * i * math.sin(0.5), 0.5)
        for i in range(5)
    ]
    for _, v, w in body_rates(line):
        assert v == pytest.approx(0.3)
        assert w == pytest.approx(0.0)
    # Across the +-pi seam: the yaw rate stays +0.8 rad/s.
    turn = [
        (0.02 * i, 1.0, 2.0, math.remainder(3.1 + 0.8 * 0.02 * i, 2 * math.pi)) for i in range(5)
    ]
    for _, v, w in body_rates(turn):
        assert v == pytest.approx(0.0)
        assert w == pytest.approx(0.8)


def test_crossing_interpolates_and_handles_falling_steps():
    up = [(0.0, 0.0), (0.1, 0.1), (0.2, 0.3)]
    assert crossing(up, 0.0, 1.0, 0.0, 0.3, 0.5) == pytest.approx(0.125)
    down = [(0.0, 0.3), (0.1, 0.2), (0.2, 0.0)]
    assert crossing(down, 0.0, 1.0, 0.3, 0.0, 0.5) == pytest.approx(0.125)
    assert crossing(up, 0.0, 1.0, 0.0, 0.3, 1.5) is None


def first_order(t: float, t_on: float, dead: float, tau: float, a: float, b: float) -> float:
    if t < t_on + dead:
        return a
    return b + (a - b) * math.exp(-(t - t_on - dead) / tau)


def test_edge_metrics_recover_a_known_first_order_response():
    # Command 0 -> 0.3 m/s at t = 1 s (the controller sees it at 1.02 s), back to 0 at 4 s;
    # the true speed follows 50 ms late with tau 0.1 s.
    changes = [(0.0, 0.0, 0.0), (1.0, 0.3, 0.0), (4.0, 0.0, 0.0)]
    cmd = [(0.02 * i, 0.3 if 1.02 <= 0.02 * i < 4.02 else 0.0, 0.0) for i in range(350)]
    truth = []
    for i in range(350):
        t = 0.02 * i + 0.01
        v = (
            first_order(t, 1.02, 0.05, 0.1, 0.0, 0.3)
            if t < 4.02
            else first_order(t, 4.02, 0.05, 0.1, 0.3, 0.0)
        )
        truth.append((t, v, 0.0))
    odom = [(t + 0.03, v, w) for t, v, w in truth]
    edges = edge_metrics(changes, 7.0, cmd, truth, odom)
    assert [e.kind for e in edges] == ["v start", "v stop"]
    up, down = edges
    assert up.t_cmd == pytest.approx(1.02)
    t50 = 0.05 + 0.1 * math.log(2.0)
    assert up.true_s["0.5"] == pytest.approx(t50, abs=0.006)
    assert up.true_s["0.9"] == pytest.approx(0.05 + 0.1 * math.log(10.0), abs=0.006)
    assert up.odom_s["0.5"] == pytest.approx(t50 + 0.03, abs=0.006)
    assert up.steady_mean == pytest.approx(0.3, abs=1e-3)
    assert up.overshoot == pytest.approx(0.0, abs=1e-3)
    assert down.true_s["0.5"] == pytest.approx(t50, abs=0.006)
    assert down.steady_mean == pytest.approx(0.0, abs=1e-3)


def test_edge_without_the_command_at_the_controller_is_reported():
    changes = [(0.0, 0.0, 0.0), (1.0, 0.0, 0.8)]
    edges = edge_metrics(changes, 3.0, [(0.5, 0.0, 0.0)], [], [])
    assert edges[0].kind == "w start"
    assert edges[0].t_cmd is None
    assert edges[0].true_s == {}
