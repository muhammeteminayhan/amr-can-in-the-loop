import argparse
import os
import subprocess

from amr_bench.loop_jitter import read_probe_csv
from amr_bench.run_m4 import (
    Cell,
    analyze_cell,
    cell_from_name,
    figure,
    launch_cmd,
    launch_events,
    preconditions,
    render,
    sched_snapshot,
)


def args(**kw):
    base = dict(
        priority=80,
        ecu_priority=85,
        can="vcan_does_not_exist",
        capture=True,
        cpu="4",
        ecu_cpu="6",
    )
    base.update(kw)
    return argparse.Namespace(**base)


def test_cell_names_and_launch_arguments(tmp_path):
    c = Cell("mock", 250, fifo=False, stress=True)
    assert c.name == "mock_250hz_fifo-off_stress-on"
    cmd = launch_cmd(c, args(), tmp_path / "p.csv")
    assert cmd[:4] == ["ros2", "launch", "amr_bringup", "control.launch.py"]
    assert "thread_priority:=0" in cmd and "update_rate:=250" in cmd and "cpu:=4" in cmd
    can = launch_cmd(Cell("can", 100, fifo=True, stress=False), args(), tmp_path / "p.csv")
    assert "can.launch.py" in can
    assert "thread_priority:=80" in can and "ecu_rt_prio:=85" in can and "ecu_cpu:=6" in can


def test_missing_vcan_is_a_reason_not_a_crash():
    reason = preconditions(Cell("can", 100, fifo=False, stress=False), args())
    assert reason and "vcan_does_not_exist" in reason


def test_sched_snapshot_sees_own_session():
    p = subprocess.Popen(["sleep", "5"], start_new_session=True)
    try:
        snap = sched_snapshot(p.pid, ("sleep",))
        assert len(snap) == 1
        (entry,) = snap.values()
        assert entry["threads"] == 1
        assert entry["rt_threads"] == []
        assert entry["cpus_allowed"]
    finally:
        p.kill()
        p.wait()
    assert sched_snapshot(os.getpid(), ("no_such_process",)) == {}


def test_render_and_figure_from_a_synthetic_cell(tmp_path):
    raw = tmp_path / "raw" / "mock_100hz_fifo-off_stress-off"
    raw.mkdir(parents=True)
    t = [5_000_000_000 + k * 10_000_000 + (40_000 if k % 50 == 0 else 0) for k in range(500)]
    csv = raw / "loop_probe.csv"
    csv.write_text(
        "# loop_probe samples; update_rate_hz=100 dropped=0\nmono_ns,cm_time_ns,period_ns\n"
        + "".join(f"{x},{x},0\n" for x in t),
        encoding="ascii",
    )
    from amr_bench.loop_jitter import analyze

    ok = Cell("mock", 100, fifo=False, stress=False)
    skipped = Cell("mock", 100, fifo=True, stress=False)
    results = {
        ok.name: {"status": "ok", "raw_dir": str(raw), "loop": analyze(read_probe_csv(csv))},
        skipped.name: {"status": "not run", "reason": "rtprio limit is 0"},
    }
    meta = {"command": "x", "git": {"commit": "abc"}, "host": {}, "extra": {}, "seed": None}
    text = render([ok, skipped], results, meta, "fig.png")
    assert "| mock_100hz_fifo-on_stress-off | not run: rtprio limit is 0 |" in text
    assert "| mock_100hz_fifo-off_stress-off | ok | 399 |" in text
    assert "![Period histograms](fig.png)" in text
    png = tmp_path / "fig.png"
    assert figure([ok, skipped], results, png, "footer")
    assert png.stat().st_size > 1000


def test_reanalysis_recomputes_from_raw_files(tmp_path):
    c = Cell("mock", 100, fifo=False, stress=False)
    assert cell_from_name(c.name) == c
    assert cell_from_name("can_500hz_fifo-on_stress-on") == Cell("can", 500, True, True)
    raw = tmp_path / c.name
    raw.mkdir()
    t = [5_000_000_000 + k * 10_000_000 for k in range(500)]
    (raw / "loop_probe.csv").write_text(
        "# loop_probe samples; update_rate_hz=0 dropped=0\nmono_ns,cm_time_ns,period_ns\n"
        + "".join(f"{x},{x},0\n" for x in t),
        encoding="ascii",
    )
    stale = {"status": "ok", "raw_dir": str(raw), "loop": {"stale": True}, "sched": {}}
    r = analyze_cell(c, stale, argparse.Namespace(warmup=2.0, can="vcan0", bitrate=500e3))
    assert r["status"] == "ok" and "stale" not in r["loop"]
    assert r["loop"]["cycles"] == 299
    assert stale["loop"] == {"stale": True}  # the input is not modified
    gone = {"status": "failed", "reason": "loop_probe wrote no CSV"}
    assert analyze_cell(c, gone, argparse.Namespace(warmup=2.0)) is gone


def test_launch_events_find_the_trip_and_the_ecu_summary(tmp_path):
    log = tmp_path / "launch.log"
    log.write_text(
        "[taskset-3] [0m[INFO] [1.5] [amr_can_hw.CanSystem]: CAN drive on vcan0, link timeout"
        " 100 ms[0m\n"
        "[taskset-3] [31m[ERROR] [1797585946.901534979] [amr_can_hw.CanSystem]: on_error: ECU"
        " link timeout\x1b[0m\n"
        "[ecu_sim-1] ecu_sim: steps=65464 overruns=1 max_late_us=103704.9 state=READY\n",
        encoding="utf-8",
    )
    ev = launch_events(log)
    assert ev["host_errors"] == [{"t": 1797585946.901534979, "reason": "ECU link timeout"}]
    assert ev["link_timeout_ms"] == 100
    assert ev["ecu_sim"] == {
        "steps": 65464,
        "overruns": 1,
        "max_late_us": 103704.9,
        "state": "READY",
    }
