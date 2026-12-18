import json
import math
from dataclasses import asdict
from pathlib import Path

import pytest

from amr_bench import drive_step_report as rep
from amr_bench.drive_step import edge_metrics

REPO = Path(__file__).resolve().parents[4]


def test_acceleration_limits_come_from_the_controller_config():
    limits = rep.accel_limits(REPO / rep.CONTROLLERS)
    assert limits == {"v start": 1.0, "v stop": 2.0, "w start": 4.0, "w stop": 4.0}
    assert rep.limit_only_s("v start", 0.3, limits, 0.5) == pytest.approx(0.15)


def write_condition(d: Path, drive: str, loss: float, lag: float) -> None:
    """One run: a forward step at 1 s and a stop at 4 s, first order (tau 0.1 s) `lag` s
    behind the controller's input."""
    d.mkdir(parents=True)
    meta = {"command": "x", "git": {"commit": "abc", "dirty": False}, "seed": 1}
    meta["extra"] = {"drive": drive, "loss": loss}
    (d / "meta.json").write_text(json.dumps(meta))
    changes = [(0.0, 0.0, 0.0), (1.0, 0.3, 0.0), (4.0, 0.0, 0.0)]
    cmd = [(0.02 * i, 0.3 if 1.02 <= 0.02 * i < 4.02 else 0.0, 0.0) for i in range(350)]
    truth = []
    for i in range(350):
        t = 0.02 * i + 0.01
        if t < 4.02:
            v = 0.0 if t < 1.02 + lag else 0.3 * (1 - math.exp(-(t - 1.02 - lag) / 0.1))
        else:
            v = 0.3 if t < 4.02 + lag else 0.3 * math.exp(-(t - 4.02 - lag) / 0.1)
        truth.append((t, v, 0.0))
    edges = edge_metrics(changes, 7.0, cmd, truth, truth)
    run = {"run": 0, "edges": [asdict(e) for e in edges], "launch_problems": []}
    if drive == "can":
        run["ecu"] = ["ecu_sim_gz: steps=10 overruns=0 seq_err=3 state=ENABLED fault=NONE"]
        run["injector"] = {"applied": {"drop": 12}}
    (d / "run0.json").write_text(json.dumps(run))
    rows = "\n".join(f"{t:.4f},{v:.4f},{w:.4f}" for t, v, w in truth)
    (d / "run0_truth.csv").write_text("t_sim,vx,wz\n" + rows + "\n")


def test_report_from_raw_runs(tmp_path):
    write_condition(tmp_path / "gz", "gz", 0.0, 0.0)
    write_condition(tmp_path / "can", "can", 0.0, 0.08)
    out = tmp_path / "res" / "m6_step"
    assert (
        rep.main(
            [str(tmp_path / "gz"), str(tmp_path / "can"), "--out", str(out), "--repo", str(REPO)]
        )
        == 0
    )
    md = out.with_suffix(".md").read_text()
    assert "| forward start, 0 → 0.3 m/s | limit only | – | 30 | 150 | 270 |" in md
    assert "gz (ideal drive)" in md and "| | can | 1 |" in md
    assert "ECU state ENABLED fault NONE, seq_err 3" in md and "dropped 12 frames" in md
    assert (tmp_path / "res" / "m6_step.png").stat().st_size > 10_000
    meta = json.loads((tmp_path / "res" / "m6_step.meta.json").read_text())
    s = {c["label"]: c["summary"]["v start"] for c in meta["extra"]["conditions"].values()}
    t50 = 1000 * 0.1 * math.log(2.0)
    assert s["gz (ideal drive)"]["true_ms"]["0.5"] == pytest.approx(t50, abs=6)
    assert s["can"]["true_ms"]["0.5"] == pytest.approx(t50 + 80, abs=6)
