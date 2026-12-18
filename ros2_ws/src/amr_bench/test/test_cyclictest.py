import argparse
import json
import sys

import pytest

from amr_bench import cyclictest as ct

# A stand-in for cyclictest 2.2 as it behaves with --quiet and a histogram: the JSON layout
# of rt-tests 2.2 (keys as the real run wrote them, "cmdline:" and "rt_test_version:"
# included), the histogram file, and no per-thread summary on stdout, only the --laptop
# warning. Fixed latency distribution; exits at once.
FAKE = r"""#!{python}
import json, sys
opts = dict(a[2:].split("=", 1) for a in sys.argv[1:] if a.startswith("--") and "=" in a)
cpus = [int(c) for c in opts["affinity"].split(",")]
cycles = int(float(opts["duration"]) * 1e6 / int(opts["interval"]))
hist = {{"2": cycles - 10, "3": 8}}  # 2 cycles beyond the histogram's range
threads = {{
    str(i): {{"histogram": hist, "cycles": cycles, "min": 2, "max": 25000 + i, "avg": 2.1,
              "cpu": c, "node": 0}}
    for i, c in enumerate(cpus)
}}
json.dump({{"file_version": 1, "cmdline:": " ".join(["cyclictest", *sys.argv[1:]]),
           "rt_test_version:": "2.20", "return_code": 0, "num_threads": len(cpus),
           "resolution_in_ns": 0, "thread": threads}}, open(opts["json"], "w"))
open(opts["histfile"], "w").write("# Histogram\n")
print("WARN: not setting cpu_dma_latency to save battery power", flush=True)
import os, time
time.sleep(float(os.environ.get("FAKE_RUN_S", "0")))
"""


def args(**kw):
    base = dict(cpus=[4, 6], priority=80, interval_us=1000, duration=60.0, hist_us=20000)
    base.update(kw)
    return argparse.Namespace(**base)


def test_percentiles_from_a_histogram():
    hist = {2: 90, 3: 8, 7: 1}  # plus 1 cycle beyond the range
    assert ct.hist_percentile(hist, 100, 50) == 2.0
    assert ct.hist_percentile(hist, 100, 98) == 3.0
    assert ct.hist_percentile(hist, 100, 99) == 7.0
    assert ct.hist_percentile(hist, 100, 99.5) is None  # beyond the histogram
    with pytest.raises(ValueError):
        ct.hist_percentile({}, 0, 50)


def test_thread_stats_count_cycles_beyond_the_range():
    t = {
        "histogram": {"2": 997, "5": 1, "9": 0},
        "cycles": 1000,
        "min": 2,
        "max": 31000,
        "avg": 2.3,
        "cpu": 6,
    }
    s = ct.thread_stats(t)
    assert s["cpu"] == 6 and s["beyond_histogram"] == 2
    assert s["p50_us"] == 2.0 and s["p99_us"] == 2.0 and s["p999_us"] is None
    assert s["max_us"] == 31000.0


def test_command_line_per_policy(tmp_path):
    fifo = ct.cyclictest_cmd(ct.CtCell("fifo", False), args(), tmp_path)
    other = ct.cyclictest_cmd(ct.CtCell("other", True), args(), tmp_path)
    assert "--priority=80" in fifo and not any(a.startswith("--policy") for a in fifo)
    # -p would switch cyclictest back to SCHED_FIFO
    assert "--policy=other" in other and not any(a.startswith("--priority") for a in other)
    for cmd in (fifo, other):
        assert "--affinity=4,6" in cmd and "--threads=2" in cmd and "--laptop" in cmd
    assert ct.CtCell.from_name("ct_other_stress-on") == ct.CtCell("other", True)


def test_no_rtprio_means_not_run(monkeypatch):
    monkeypatch.setattr(ct.shutil, "which", lambda name: "/usr/bin/" + name)
    monkeypatch.setattr(ct.resource, "getrlimit", lambda _: (0, 0))
    reason = ct.preconditions(ct.CtCell("other", False), args())
    assert (
        reason == "rtprio limit is 0, needs 1 (cyclictest checks for SCHED_FIFO rights even then)"
    )
    assert ct.preconditions(ct.CtCell("fifo", False), args()) == "rtprio limit is 0, needs 80"


def test_end_to_end_with_a_stand_in(tmp_path, monkeypatch):
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    fake = bin_dir / "cyclictest"
    fake.write_text(FAKE.format(python=sys.executable), encoding="utf-8")
    fake.chmod(0o755)
    monkeypatch.setenv("PATH", f"{bin_dir}:/usr/bin:/bin")
    monkeypatch.setattr(ct.resource, "getrlimit", lambda _: (95, 95))
    monkeypatch.setattr(ct.os, "sched_getaffinity", lambda _: set(range(8)))
    out = tmp_path / "results" / "ct"
    rc = ct.main(
        [
            "--stress",
            "off",
            "--duration",
            "2",
            "--hist-us",
            "20",
            "--out",
            str(out),
            "--repo",
            str(tmp_path),
        ]
    )
    assert rc == 0
    text = out.with_suffix(".md").read_text(encoding="utf-8")
    row = "| FIFO 80, stress off | ok | 4 | 2,000 | 2 / 2 / 2 / 3 / > 20 / 25,000 | 2 |"
    assert row in text
    assert "| SCHED_OTHER, stress off | ok | 6 |" in text
    assert "![Latency tails](ct_tail.png)" in text
    assert out.with_name("ct_tail.png").stat().st_size > 1000
    meta = json.loads(out.with_suffix(".meta.json").read_text(encoding="utf-8"))
    assert meta["extra"]["rt_tests_version"] == "2.20"
    cell = meta["extra"]["cells"]["ct_fifo_stress-off"]
    assert cell["checked_by"] == "cyclictest's command line and exit code"  # it exited at once
    # A command line without the priority fails the cell instead of passing as SCHED_FIFO.
    js = out.parent / "raw" / "ct" / "ct_fifo_stress-off" / "cyclictest.json"
    doc = json.loads(js.read_text(encoding="utf-8"))
    doc["cmdline:"] = doc["cmdline:"].replace("--priority=80", "--policy=other")
    js.write_text(json.dumps(doc), encoding="utf-8")
    again = ct.analyze_cell(ct.CtCell("fifo", False), cell, args(duration=2))
    assert again["status"] == "failed" and "no --priority=80" in again["reason"]


def sched(*threads):
    rt = [
        {"tid": 100 + i, "name": "cyclictest", "policy": pol, "rt_priority": prio, "last_cpu": cpu}
        for i, (pol, prio, cpu) in enumerate(threads)
    ]
    return {"cyclictest[99]": {"cpus_allowed": "0-19", "rt_threads": rt, "threads": 3}}


def test_policy_from_proc_wins_over_the_command_line():
    doc = {"cmdline:": "cyclictest --priority=80", "return_code": 0}
    fifo, other = ct.CtCell("fifo", False), ct.CtCell("other", False)
    ok = sched(("FIFO", 80, 4), ("FIFO", 80, 6))
    assert ct.check_policy(fifo, doc, ok, args()) == (None, "/proc")
    low = sched(("FIFO", 3, 4), ("FIFO", 80, 6))
    assert (
        ct.check_policy(fifo, doc, low, args())[0] == "2 SCHED_FIFO threads at [3, 80], not 2 at 80"
    )
    one_cpu = sched(("FIFO", 80, 4), ("FIFO", 80, 4))
    assert ct.check_policy(fifo, doc, one_cpu, args())[0] == "SCHED_FIFO threads on CPUs [4, 4]"
    assert ct.check_policy(other, doc, sched(), args()) == (None, "/proc")
    assert "real-time threads" in ct.check_policy(other, doc, ok, args())[0]
    failed = {"cmdline:": "cyclictest --priority=80", "return_code": 255}
    assert ct.check_policy(fifo, failed, None, args())[0] == "cyclictest returned 255"
    mixed = {"cmdline:": "cyclictest --policy=other --priority=80", "return_code": 0}
    assert "SCHED_OTHER alone" in ct.check_policy(other, mixed, None, args())[0]


def test_policy_read_from_proc_while_it_runs(tmp_path, monkeypatch):
    bin_dir = tmp_path / "bin"
    bin_dir.mkdir()
    fake = bin_dir / "cyclictest"
    fake.write_text(FAKE.format(python=sys.executable), encoding="utf-8")
    fake.chmod(0o755)
    monkeypatch.setenv("PATH", f"{bin_dir}:/usr/bin:/bin")
    monkeypatch.setenv("FAKE_RUN_S", "1.5")
    monkeypatch.setattr(ct.resource, "getrlimit", lambda _: (95, 95))
    monkeypatch.setattr(ct.os, "sched_getaffinity", lambda _: set(range(8)))
    out = tmp_path / "ct"
    argv = ["--stress", "off", "--duration", "1", "--snapshot-after", "0.5"]
    rc = ct.main([*argv, "--out", str(out), "--repo", str(tmp_path)])
    cells = json.loads(out.with_suffix(".meta.json").read_text(encoding="utf-8"))["extra"]["cells"]
    other, fifo = cells["ct_other_stress-off"], cells["ct_fifo_stress-off"]
    assert other["checked_by"] == "/proc" and other["status"] == "ok"
    # The stand-in cannot be SCHED_FIFO: /proc shows it, whatever its command line says.
    assert fifo["checked_by"] == "/proc" and fifo["status"] == "failed"
    assert fifo["reason"] == "0 SCHED_FIFO threads at [], not 2 at 80"
    assert rc == 1
