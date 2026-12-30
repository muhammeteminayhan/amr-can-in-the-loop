import json
from pathlib import Path

from amr_bench import nav_report

REPO = Path(__file__).resolve().parents[4]


def leg(goal, ok=True, status="succeeded", t=10.0, path=3.0, clear=0.3, rec=0):
    return {
        "goal": goal,
        "status": status,
        "success": ok,
        "sim_s": t,
        "wall_s": t,
        "path_m": path,
        "min_clearance_m": clear,
        "nearest": "wall",
        "collisions": 0,
        "contact_s": 0.0,
        "recoveries": rec,
        "final_xy_err_m": 0.2,
        "final_yaw_err_rad": 0.1,
        "cm_stop_s": 0.0,
        "cm_slow_s": 0.5,
    }


def write_condition(d: Path, drive: str, loss: float, runs: list[dict]) -> None:
    d.mkdir(parents=True)
    meta = {
        "command": "x",
        "git": {"commit": "abc", "dirty": False},
        "seed": 1,
        "extra": {"drive": drive, "loss": loss, "goals": "test", "goals_sha256_locked": "cc09"},
    }
    (d / "meta.json").write_text(json.dumps(meta))
    for r in runs:
        (d / f"run{r['run']}.json").write_text(json.dumps(r))
        (d / f"run{r['run']}_track.csv").write_text("t_sim,x,y,yaw\n0,0,0,0\n1,1,0,0\n")


def run(k, legs, **extra):
    r = {
        "run": k,
        "legs": legs,
        "clock_rtf": {"overall": 0.98, "min_window": 0.7, "max_window": 1.0},
        "use_sim_time": [
            {"node": "/amcl", "use_sim_time": True},
            {"node": "/gz_ros2_control", "use_sim_time": False, "note": "plugin"},
        ],
        "stamp_age": {"/scan": {"n": 5, "median_s": 0.0, "max_abs_s": 0.25}},
        "launch_problems": [],
        "shutdown_crashes": [
            "[ERROR] [collision_monitor-18]: process has died [pid 1, exit code -11, cmd 'x']"
        ],
    }
    r.update(extra)
    return r


def test_report_from_raw_runs(tmp_path: Path):
    gz = tmp_path / "gz"
    can5 = tmp_path / "can5"
    write_condition(
        gz, "gz", 0.0, [run(0, [leg("a"), leg("b", t=20)]), run(1, [leg("a"), leg("b")])]
    )
    write_condition(
        can5,
        "can",
        0.05,
        [
            run(
                0,
                [leg("a", rec=1), leg("b", ok=False, status="aborted")],
                injector={"applied": {"drop": 50}, "received": {"host": 600, "ecu": 400}},
                ecu=[
                    "ecu_sim_gz: steps=100 overruns=0 max_late_us=80.5 rx=10 crc_err=0 seq_err=3 "
                    "repeated=0 unknown=0 rx_budget_hits=0 tx_fail=0 cmd=9 state=x fault=y"
                ],
            ),
            {"run": 1, "error": "Nav2 not ready: no /clock", "legs": []},
        ],
    )
    conds = [nav_report.load_condition(gz), nav_report.load_condition(can5)]
    assert [c.label for c in conds] == ["gz (ideal drive)", "can + 5 % loss"]
    goals = nav_report.goal_names(conds)
    assert goals == ["a", "b"]

    s = nav_report.summarize(conds[1], len(goals))
    assert (s["planned"], s["legs"], s["success"], s["nav2_succeeded"]) == (4, 2, 1, 1)
    assert s["not_started"] == [1]
    assert s["recoveries"] == 1

    text = nav_report.render(conds, goals, {"git": {}, "host": {}}, "fig.png")
    assert (
        "| gz (ideal drive) | 2 | 4 / 4 | 4 / 4 | 25.0 | 6.00 | 0.30 | 0 | 0 | 0.0 / 2.0 |" in text
    )
    assert "| can + 5 % loss | 2 | 1 / 4 | 1 / 4 | – |" in text
    assert "runs [1] never reached a ready Nav2" in text
    assert "| b | 2/2 · 15.0 s · 3.00 m · 0.30 m | 0/1 · – s · – m · 0.30 m · aborted |" in text
    assert "| can + 5 % loss | 1,000 | 50 (5.00 %) | 0 | 80.5 | 0 / 3 |" in text
    assert "/gz_ros2_control" in text and "Unexplained" in text
    assert "collision_monitor" in text  # the shutdown crash is reported, not hidden


def test_main_writes_report_meta_and_figure(tmp_path: Path):
    gz = tmp_path / "raw" / "gz"
    write_condition(gz, "gz", 0.0, [run(0, [leg("room_a"), leg("home")])])
    out = tmp_path / "m6_nav"
    notes = tmp_path / "notes.md"
    notes.write_text("RTF differs between the boots.\n", encoding="utf-8")
    args = [str(gz), "--out", str(out), "--repo", str(REPO), "--notes", str(notes)]
    assert nav_report.main(args) == 0
    text = out.with_suffix(".md").read_text()
    assert "## Notes\n\nRTF differs between the boots." in text
    assert (tmp_path / "m6_nav_paths.png").stat().st_size > 10_000
    meta = json.loads(out.with_suffix(".meta.json").read_text())
    assert next(iter(meta["extra"]["conditions"].values()))["label"] == "gz (ideal drive)"


def test_power_columns(tmp_path: Path):
    def delivery(limit_min, low, n, mhz):
        return {
            "n": 100,
            "max_gap_ms": 20.0,
            "gaps_over_ms": {"50": 0, "100": 0, "200": 0},
            "max_sim_ms_per_100ms_wall": 101.0,
            "power": {
                "n": n,
                "limit_min_w": limit_min,
                "samples_limit_at_or_below_15w": low,
                "mhz_mean_min": mhz,
            },
        }

    gz = tmp_path / "gz"
    can = tmp_path / "can"
    write_condition(gz, "gz", 0.0, [run(0, [leg("a")])])  # older run: no probe data
    runs = [
        run(0, [leg("a")], clock_delivery=delivery(10.0, 45, 200, 400)),
        run(1, [leg("a")], clock_delivery=delivery(22.0, 0, 190, 1300)),
    ]
    write_condition(can, "can", 0.0, runs)
    conds = [nav_report.load_condition(gz), nav_report.load_condition(can)]
    text = nav_report.render(conds, ["a"], {"git": {}, "host": {}}, "fig.png")
    assert "| not recorded | not recorded |" in text
    assert "| 10, 45 of 390 s | 400 |" in text
