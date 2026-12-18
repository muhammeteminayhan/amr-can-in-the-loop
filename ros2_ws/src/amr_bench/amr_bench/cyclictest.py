"""M4 baseline: cyclictest wake-up latency on the controller manager's and ECU simulator's CPUs.

cyclictest (rt-tests) sleeps to an absolute deadline every interval and records how late
each wake-up came. That is the operating system's share of the controller manager's loop
lateness: same kernel, CPUs, priority and stress load, without the ROS work. Unlike the
loop probe's lateness (relative to the earliest cycle, a lower bound) it is absolute.

Cells: SCHED_OTHER / SCHED_FIFO x stress-ng off / on, one measurement thread per CPU
(default 4 and 6, as in the M4 runs), each cell one cyclictest run. cyclictest checks at
start that it may switch to SCHED_FIFO even with --policy=other, so every cell needs a
shell whose RLIMIT_RTPRIO is at least 1, and the FIFO cells one of at least --priority.
PM QoS stays off (--laptop): /dev/cpu_dma_latency is root-only, and nothing held it during
the controller-manager runs either.

    python3 -m amr_bench.cyclictest --out results/m4_cyclictest
    python3 -m amr_bench.cyclictest --reanalyze --out results/m4_cyclictest

Raw files (cyclictest's JSON and histogram, its summary, stress-ng's log) go to
results/raw/<name>/<cell>/; the table, the figure and the metadata to results/.
"""

from __future__ import annotations

import argparse
import json
import os
import resource
import shutil
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from amr_bench import metadata, plots
from amr_bench.run_m4 import STRESS_CMD, Proc, sched_snapshot
from amr_bench.stats import nearest_rank


@dataclass(frozen=True)
class CtCell:
    policy: str  # "other" or "fifo"
    stress: bool

    @property
    def name(self) -> str:
        return f"ct_{self.policy}_stress-{'on' if self.stress else 'off'}"

    @classmethod
    def from_name(cls, name: str) -> CtCell:
        _, policy, stress = name.split("_")
        return cls(policy, stress.endswith("on"))

    def label(self, priority: int) -> str:
        pol = f"FIFO {priority}" if self.policy == "fifo" else "SCHED_OTHER"
        return f"{pol}, stress {'on' if self.stress else 'off'}"


def cyclictest_cmd(cell: CtCell, args: argparse.Namespace, d: Path) -> list[str]:
    cmd = [
        "cyclictest",
        "--quiet",
        "--mlockall",
        "--laptop",
        f"--threads={len(args.cpus)}",
        f"--affinity={','.join(str(c) for c in args.cpus)}",
        f"--interval={args.interval_us}",
        f"--duration={int(args.duration)}",
        f"--histogram={args.hist_us}",
        f"--histfile={d / 'hist.txt'}",
        f"--json={d / 'cyclictest.json'}",
    ]
    # -p/--priority switches cyclictest to SCHED_FIFO, so SCHED_OTHER gets no priority.
    if cell.policy == "fifo":
        cmd.append(f"--priority={args.priority}")
    else:
        cmd.append("--policy=other")
    return cmd


def preconditions(cell: CtCell, args: argparse.Namespace) -> str | None:
    if shutil.which("cyclictest") is None:
        return "cyclictest (rt-tests) is not installed"
    soft, _ = resource.getrlimit(resource.RLIMIT_RTPRIO)
    need = args.priority if cell.policy == "fifo" else 1
    if soft != resource.RLIM_INFINITY and soft < need:
        why = " (cyclictest checks for SCHED_FIFO rights even then)" if need == 1 else ""
        return f"rtprio limit is {soft}, needs {need}{why}"
    missing = [c for c in args.cpus if c not in os.sched_getaffinity(0)]
    if missing:
        return f"CPU {missing} not available"
    if cell.stress and shutil.which("stress-ng") is None:
        return "stress-ng is not installed"
    return None


def run_cell(cell: CtCell, args: argparse.Namespace, raw: Path) -> dict[str, Any]:
    reason = preconditions(cell, args)
    if reason:
        return {"status": "not run", "reason": reason}
    d = raw / cell.name
    d.mkdir(parents=True, exist_ok=True)
    for f in ("cyclictest.json", "hist.txt", "stdout.txt"):
        (d / f).unlink(missing_ok=True)
    cmd = cyclictest_cmd(cell, args, d)
    result: dict[str, Any] = {"status": "ok", "raw_dir": str(d), "command": " ".join(cmd)}
    stress = None
    try:
        if cell.stress:
            dur = int(args.duration + 30)
            stress = Proc([*STRESS_CMD, "--timeout", f"{dur}s"], d / "stress.log")
            time.sleep(args.stress_lead)
        ct = Proc(cmd, d / "stdout.txt")
        # The measurement threads' policy, priority and CPU, read from /proc while they run.
        deadline = time.monotonic() + args.snapshot_after
        while ct.alive() and time.monotonic() < deadline:
            time.sleep(0.1)
        if ct.alive():
            result["sched"] = sched_snapshot(ct.p.pid, ("cyclictest",))
        try:
            result["returncode"] = ct.p.wait(timeout=args.duration + 60)
        except subprocess.TimeoutExpired:
            result["returncode"] = None
        ct.stop()
    finally:
        if stress is not None:
            stress.stop()
    return analyze_cell(cell, result, args)


def hist_percentile(hist: dict[int, int], total: int, q: float) -> float | None:
    """Nearest-rank percentile (q in [0, 100]) from 1 us buckets; ``total`` includes the
    cycles beyond the histogram's range, for which None is returned."""
    if total <= 0:
        raise ValueError("no cycles")
    rank = nearest_rank(q, total)
    seen = 0
    for bucket in sorted(hist):
        seen += hist[bucket]
        if seen >= rank:
            return float(bucket)
    return None


def thread_stats(t: dict[str, Any]) -> dict[str, Any]:
    hist = {int(k): int(v) for k, v in t.get("histogram", {}).items() if int(v)}
    cycles = int(t["cycles"])
    out: dict[str, Any] = {
        "cpu": int(t["cpu"]),
        "cycles": cycles,
        "min_us": float(t["min"]),
        "avg_us": float(t["avg"]),
        "max_us": float(t["max"]),
        "beyond_histogram": cycles - sum(hist.values()),
    }
    for key, q in (("p50_us", 50), ("p99_us", 99), ("p999_us", 99.9), ("p9999_us", 99.99)):
        out[key] = hist_percentile(hist, cycles, q) if cycles else None
    return out


def check_policy(
    cell: CtCell, doc: dict[str, Any], sched: dict[str, Any] | None, args: argparse.Namespace
) -> tuple[str | None, str]:
    """(failure reason or None, how it was checked). With --quiet and a histogram cyclictest
    prints no per-thread summary, so the evidence is /proc, read while it ran, or else its
    JSON: the command line it ran and its exit code (a thread that cannot get its policy and
    priority makes it exit with 'FATAL: timerthread<n>: failed to set priority')."""
    n = len(args.cpus)
    if sched:
        rt = [t for proc in sched.values() for t in proc["rt_threads"]]
        if cell.policy == "fifo":
            prios = sorted({t["rt_priority"] for t in rt})
            cpus = sorted(t["last_cpu"] for t in rt)
            if len(rt) != n or prios != [args.priority]:
                return (
                    f"{len(rt)} SCHED_FIFO threads at {prios}, not {n} at {args.priority}",
                    "/proc",
                )
            if cpus != sorted(args.cpus):
                return f"SCHED_FIFO threads on CPUs {cpus}", "/proc"
        elif rt:
            return f"{len(rt)} real-time threads although SCHED_OTHER was asked for", "/proc"
        return None, "/proc"
    how = "cyclictest's command line and exit code"
    cmdline = str(doc.get("cmdline:") or doc.get("cmdline") or "")
    if doc.get("return_code") not in (0, None):
        return f"cyclictest returned {doc.get('return_code')}", how
    opts = cmdline.split()
    if cell.policy == "fifo" and f"--priority={args.priority}" not in opts:
        return f"command line has no --priority={args.priority}", how
    if cell.policy == "other" and (
        "--policy=other" not in opts or any(o.startswith(("--priority", "-p")) for o in opts)
    ):
        return "command line does not ask for SCHED_OTHER alone", how
    return None, how


def analyze_cell(cell: CtCell, result: dict[str, Any], args: argparse.Namespace) -> dict:
    """(Re)compute a measured cell's statistics from its raw files."""
    if "raw_dir" not in result:
        return result
    drop = ("threads", "reason", "summary", "checked_by")
    result = {k: v for k, v in result.items() if k not in drop}
    result["status"] = "ok"
    d = Path(result["raw_dir"])
    stdout = (d / "stdout.txt").read_text(encoding="utf-8", errors="replace")
    if result.get("returncode") != 0:
        last = stdout.strip().splitlines()[-1:] or ["no output"]
        result.update(
            status="failed", reason=f"cyclictest exit {result.get('returncode')}: {last[0]}"
        )
        return result
    try:
        doc = json.loads((d / "cyclictest.json").read_text(encoding="utf-8"))
    except (OSError, ValueError) as e:
        result.update(status="failed", reason=f"no cyclictest JSON ({e})")
        return result
    threads = [thread_stats(doc["thread"][k]) for k in sorted(doc["thread"], key=int)]
    result["threads"] = threads
    result["rt_tests_version"] = doc.get("rt_test_version") or doc.get("rt_test_version:")
    reason, how = check_policy(cell, doc, result.get("sched"), args)
    result["checked_by"] = how
    if reason:
        result.update(status="failed", reason=reason)
    elif sorted(t["cpu"] for t in threads) != sorted(args.cpus):
        result.update(status="failed", reason=f"threads on CPUs {[t['cpu'] for t in threads]}")
    expected = args.duration * 1e6 / args.interval_us
    short = [t["cpu"] for t in threads if t["cycles"] < 0.95 * expected]
    if result["status"] == "ok" and short:
        result.update(status="failed", reason=f"too few cycles on CPU {short}")
    return result


def _fmt(x: float | None, limit: int) -> str:
    if x is None:
        return f"> {limit:,}"
    return f"{x:,.0f}"


def render(cells: list[CtCell], results: dict[str, dict], meta: dict, figure: str | None) -> str:
    extra = meta.get("extra", {})
    host = meta.get("host", {})
    hist_us = int(extra.get("hist_us", 0))
    prio = int(extra.get("priority", 0))
    lines = [
        "# M4 baseline: cyclictest wake-up latency",
        "",
        "Latency: how late a thread woke up after an absolute `clock_nanosleep` deadline"
        " (cyclictest), in microseconds, one measurement thread per CPU. This is the"
        " operating system's share of the controller-manager loop lateness in"
        " [m4_loop_mock.md](m4_loop_mock.md) and [m4_can.md](m4_can.md), measured on the"
        " same CPUs, priority and stress load. Percentiles are nearest-rank over 1 µs"
        f" buckets; cycles beyond the {hist_us:,} µs histogram count in the percentiles"
        ' (shown as "> range") and the maximum is exact.',
        "",
        "| Cell | Status | CPU | Cycles | min / p50 / p99 / p99.9 / p99.99 / max (µs)"
        " | Beyond histogram | Policy checked from |",
        "|---|---|---|---|---|---|---|",
    ]
    for c in cells:
        r = results[c.name]
        status = r["status"] + (f": {r['reason']}" if r.get("reason") else "")
        threads = r.get("threads") or []
        if not threads:
            lines.append(f"| {c.label(prio)} | {status} | | | | | |")
            continue
        for t in threads:
            vals = " / ".join(
                _fmt(t[k], hist_us)
                for k in ("min_us", "p50_us", "p99_us", "p999_us", "p9999_us", "max_us")
            )
            lines.append(
                f"| {c.label(prio)} | {status} | {t['cpu']} | {t['cycles']:,} | {vals}"
                f" | {t['beyond_histogram']:,} | {r.get('checked_by', '')} |"
            )
    lines += [
        "",
        f"Setup: {extra.get('duration_s')} s per cell, interval {extra.get('interval_us')} µs,"
        f" CPUs {', '.join(str(c) for c in extra.get('cpus', []))}, mlockall, no PM QoS"
        f" latency hold (`--laptop`); stress: `{' '.join(STRESS_CMD)}`, started"
        f" {extra.get('stress_lead_s')} s before cyclictest; kernel {host.get('kernel')}"
        f" (not PREEMPT_RT), governor {host.get('governor')}; rt-tests"
        f" {extra.get('rt_tests_version') or '?'}.",
    ]
    if figure:
        lines += [
            "",
            f"![Latency tails]({figure})",
            "",
            "Figure: fraction of cycles whose latency was at least x (p99 reads at 1 %, p99.9"
            " at 0.1 %). A curve stops at the histogram's range when cycles fell beyond it; a"
            " dot then marks the exact maximum, at one cycle.",
        ]
    orig = extra.get("reanalysis_of")
    if orig:
        sha = ((orig.get("git") or {}).get("commit") or "unknown")[:12]
        lines += [
            "",
            f"Measured by `{orig.get('command')}` at commit `{sha}` on"
            f" {orig.get('timestamp_utc')}; the tables were recomputed from those raw files:",
        ]
    lines += ["", metadata.markdown_footer(meta), ""]
    return "\n".join(lines)


def tail_of(d: Path, cpu: int) -> tuple[list[float], list[float], tuple[float, float] | None]:
    """Exceedance curve of one thread from the raw JSON: P(latency >= x) at every bucket."""
    doc = json.loads((d / "cyclictest.json").read_text(encoding="utf-8"))
    t = next(v for v in doc["thread"].values() if int(v["cpu"]) == cpu)
    hist = sorted((int(k), int(v)) for k, v in t.get("histogram", {}).items() if int(v))
    total = int(t["cycles"])
    xs: list[float] = []
    ys: list[float] = []
    below = 0
    for bucket, count in hist:
        xs.append(max(float(bucket), 0.5))  # bucket 0 (< 1 us) drawn at 0.5 us on log x
        ys.append((total - below) / total)
        below += count
    beyond = total - below
    end = (float(t["max"]), 1.0 / total) if beyond else None
    if not beyond and xs:
        xs.append(float(t["max"]) + 1.0)  # close the last step at the maximum
        ys.append(ys[-1])
    return xs, ys, end


def figure(cells: list[CtCell], results: dict[str, dict], path: Path, footer: str, args) -> bool:
    panels = []
    for cpu in args.cpus:
        tails = []
        for c in cells:
            r = results[c.name]
            if r["status"] != "ok":
                continue
            xs, ys, end = tail_of(Path(r["raw_dir"]), cpu)
            tails.append(
                plots.Tail(
                    label=c.label(args.priority),
                    x=xs,
                    y=ys,
                    color=plots.BLUE if c.policy == "fifo" else plots.ORANGE,
                    dashed=c.stress,
                    end=end,
                )
            )
        if tails:
            panels.append(plots.TailPanel(f"CPU {cpu}", tails))
    if not panels:
        return False
    plots.tail_panels(
        panels,
        path,
        xlabel="wake-up latency (µs, log)",
        ylabel="cycles with latency ≥ x",
        title="cyclictest wake-up latency tail",
        footer=footer,
    )
    return True


def write_outputs(cells: list[CtCell], results: dict, meta: dict, args) -> int:
    out_md = args.out.with_suffix(".md")
    png = args.out.with_name(args.out.name + "_tail.png")
    git = meta.get("git", {})
    dirty = " (dirty tree)" if git.get("dirty") else ""
    orig = meta.get("extra", {}).get("reanalysis_of")
    measured = ""
    if orig:
        sha = ((orig.get("git") or {}).get("commit") or "unknown")[:12]
        measured = f"measured at commit {sha} · {orig.get('timestamp_utc')} · recomputed at "
    footer = (
        f"{measured}commit {(git.get('commit') or 'unknown')[:12]}{dirty} ·"
        f" {meta['timestamp_utc']} · command, setup and tables: {out_md.name}"
    )
    versions = {r.get("rt_tests_version") for r in results.values() if r.get("rt_tests_version")}
    meta["extra"]["rt_tests_version"] = ", ".join(sorted(versions)) or None
    has_fig = figure(cells, results, png, footer, args)
    out_md.write_text(render(cells, results, meta, png.name if has_fig else None), encoding="utf-8")
    metadata.write(meta, args.out.with_suffix(".meta.json"))
    print(f"cyclictest: wrote {out_md}", flush=True)
    return 0 if all(results[c.name]["status"] != "failed" for c in cells) else 1


def reanalyze(args: argparse.Namespace, argv: list[str] | None) -> int:
    old = json.loads(args.out.with_suffix(".meta.json").read_text(encoding="utf-8"))
    extra = dict(old["extra"])
    for k in ("cpus", "interval_us", "hist_us", "priority"):
        setattr(args, k, extra[k])
    args.duration = extra["duration_s"]
    # The metadata's keys are sorted: restore the measuring order (SCHED_OTHER first).
    cells = sorted(
        (CtCell.from_name(n) for n in extra["cells"]), key=lambda c: (c.policy == "fifo", c.stress)
    )
    results = {c.name: analyze_cell(c, extra["cells"][c.name], args) for c in cells}
    extra["cells"] = results
    # A reanalysis of a reanalysis still names the run that measured.
    extra["reanalysis_of"] = extra.get("reanalysis_of") or {
        k: old.get(k) for k in ("command", "git", "timestamp_utc", "host", "seed")
    }
    meta = metadata.collect(
        args.repo,
        ["python3", "-m", "amr_bench.cyclictest", *(sys.argv[1:] if argv is None else argv)],
        extra=extra,
    )
    meta["host"] = old.get("host", meta["host"])
    return write_outputs(cells, results, meta, args)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--policy", nargs="+", choices=["other", "fifo"], default=["other", "fifo"])
    ap.add_argument("--stress", nargs="+", choices=["off", "on"], default=["off", "on"])
    ap.add_argument("--cpus", type=int, nargs="+", default=[4, 6])
    ap.add_argument("--priority", type=int, default=80, help="as the controller manager")
    ap.add_argument("--interval-us", type=int, default=1000)
    ap.add_argument("--duration", type=float, default=60.0, help="s per cell")
    ap.add_argument("--hist-us", type=int, default=20000, help="histogram range")
    ap.add_argument("--stress-lead", type=float, default=3.0, help="s of stress before")
    ap.add_argument("--snapshot-after", type=float, default=3.0, help="s, /proc snapshot")
    ap.add_argument("--out", type=Path, required=True, help="results/<name> (no suffix)")
    ap.add_argument("--raw", type=Path, help="default: results/raw/<name>")
    ap.add_argument("--repo", type=Path, default=Path.cwd())
    ap.add_argument("--reanalyze", action="store_true", help="recompute from the raw files")
    args = ap.parse_args(argv)
    if args.reanalyze:
        return reanalyze(args, argv)

    cells = [CtCell(p, s == "on") for p in args.policy for s in args.stress]
    raw = args.raw or args.out.parent / "raw" / args.out.name
    est = len(cells) * (args.duration + args.stress_lead + 2)
    print(f"cyclictest: {len(cells)} cells, about {est / 60:.0f} min", flush=True)
    others = subprocess.run(
        ["pgrep", "-c", "-f", "ros2_control_node|gzserver|ign gazebo|ecu_sim"],
        capture_output=True,
        text=True,
        check=False,
    ).stdout.strip()
    load_at_start = os.getloadavg()
    results: dict[str, dict] = {}
    for c in cells:
        print(f"cyclictest: {c.name} ...", flush=True)
        r = results[c.name] = run_cell(c, args, raw)
        detail = r.get("reason", "")
        for t in r.get("threads", []):
            p99 = _fmt(t["p99_us"], args.hist_us)
            detail += f" CPU {t['cpu']}: p99 {p99} us, max {t['max_us']:,.0f} us;"
        print(f"cyclictest: {c.name}: {r['status']} {detail}", flush=True)

    meta = metadata.collect(
        args.repo,
        ["python3", "-m", "amr_bench.cyclictest", *(sys.argv[1:] if argv is None else argv)],
        extra={
            "duration_s": args.duration,
            "interval_us": args.interval_us,
            "hist_us": args.hist_us,
            "cpus": args.cpus,
            "priority": args.priority,
            "stress_lead_s": args.stress_lead,
            "rtprio_limit": resource.getrlimit(resource.RLIMIT_RTPRIO)[0],
            "stress_cmd": STRESS_CMD,
            "other_ros_or_sim_processes_at_start": others,
            "loadavg_at_start": load_at_start,
            "cells": results,
        },
    )
    return write_outputs(cells, results, meta, args)


if __name__ == "__main__":
    sys.exit(main())
