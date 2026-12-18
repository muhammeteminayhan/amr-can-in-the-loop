"""M4 timing runs over update rate x SCHED_FIFO x CPU stress.

Every cell launches the stack (mock: controller manager with mock hardware; can: ECU
simulator on vcan + the CAN hardware interface), waits until loop_probe is active,
measures for --duration seconds, deactivates loop_probe (which writes its CSV), stops
everything and analyses:

- loop timing of the controller manager (amr_bench.loop_jitter), every cell;
- can mode with --capture: bus timing from candump (amr_bench.bus_timing) and the
  command latency, velocity command -> WHEEL_CMD (amr_bench.cmd_latency).

The scheduling policy that the controller-manager threads really ran with is read from
/proc during the run: a FIFO cell where FIFO was not granted is reported as failed.
Cells whose preconditions are missing (no rtprio limit, no stress-ng, no vcan) are
listed as "not run" with the reason. Raw files go to results/raw/ (not committed).

    scripts/ws_exec.sh python3 -m amr_bench.run_m4 --hw mock --duration 60 \\
        --out results/m4_loop_mock
"""

from __future__ import annotations

import argparse
import json
import os
import re
import resource
import shutil
import signal
import subprocess
import sys
import time
from dataclasses import dataclass
from pathlib import Path
from typing import Any

from amr_bench import bus_timing, can_log, cmd_latency, loop_jitter, metadata, plots

POLICY = {0: "OTHER", 1: "FIFO", 2: "RR", 3: "BATCH", 5: "IDLE", 6: "DEADLINE"}
STRESS_CMD = ["stress-ng", "--cpu", "0", "--vm", "2", "--vm-bytes", "256M", "--switch", "4"]


@dataclass(frozen=True)
class Cell:
    hw: str
    rate: int
    fifo: bool
    stress: bool

    @property
    def name(self) -> str:
        return (
            f"{self.hw}_{self.rate}hz_fifo-{'on' if self.fifo else 'off'}"
            f"_stress-{'on' if self.stress else 'off'}"
        )


class CellError(RuntimeError):
    pass


class Proc:
    """A child in its own session, so the whole launch tree can be signalled."""

    def __init__(self, cmd: list[str], out: Path, merge_stderr: bool = True):
        self.cmd = cmd
        self._out = out.open("w", encoding="utf-8")
        self.p = subprocess.Popen(
            cmd,
            stdout=self._out,
            stderr=subprocess.STDOUT if merge_stderr else subprocess.DEVNULL,
            start_new_session=True,
        )

    def alive(self) -> bool:
        return self.p.poll() is None

    def stop(self, timeout: float = 20.0) -> int | None:
        for sig, wait in ((signal.SIGINT, timeout), (signal.SIGTERM, 5.0), (signal.SIGKILL, 5.0)):
            if not self.alive():
                break
            try:
                os.killpg(self.p.pid, sig)
            except ProcessLookupError:
                break
            try:
                self.p.wait(wait)
            except subprocess.TimeoutExpired:
                continue
        self._out.close()
        return self.p.returncode


class ControllerManager:
    def __init__(self) -> None:
        import rclpy
        from controller_manager_msgs.srv import ListControllers, SwitchController

        self._rclpy = rclpy
        self._switch_type = SwitchController
        self._list_type = ListControllers
        rclpy.init()
        self.node = rclpy.create_node("amr_bench_run_m4")
        self.list_cli = self.node.create_client(
            ListControllers, "/controller_manager/list_controllers"
        )
        self.switch_cli = self.node.create_client(
            SwitchController, "/controller_manager/switch_controller"
        )

    def _call(self, client, request, timeout: float = 5.0):
        if not client.wait_for_service(timeout_sec=timeout):
            return None
        future = client.call_async(request)
        self._rclpy.spin_until_future_complete(self.node, future, timeout_sec=timeout)
        return future.result()

    def state(self, name: str) -> str | None:
        res = self._call(self.list_cli, self._list_type.Request(), timeout=2.0)
        if res is None:
            return None
        return next((c.state for c in res.controller if c.name == name), None)

    def wait_active(self, name: str, timeout: float, alive) -> bool:
        end = time.monotonic() + timeout
        while time.monotonic() < end and alive():
            if self.state(name) == "active":
                return True
            time.sleep(0.5)
        return False

    def deactivate(self, name: str) -> bool:
        req = self._switch_type.Request()
        req.deactivate_controllers = [name]
        req.strictness = self._switch_type.Request.STRICT
        req.timeout.sec = 10
        res = self._call(self.switch_cli, req, timeout=15.0)
        return bool(res is not None and res.ok)

    def close(self) -> None:
        self.node.destroy_node()
        self._rclpy.shutdown()


def _stat_fields(path: Path) -> tuple[str, list[str]] | None:
    try:
        raw = path.read_text(encoding="ascii", errors="replace")
    except OSError:
        return None
    comm = raw[raw.index("(") + 1 : raw.rindex(")")]
    return comm, raw[raw.rindex(")") + 2 :].split()


def sched_snapshot(session_id: int, comms: tuple[str, ...]) -> dict[str, Any]:
    """Threads of the processes in the session whose name starts with one of comms.

    /proc/<pid>/task/<tid>/stat fields (1-based): 6 session, 39 processor, 40 rt_priority,
    41 policy; after the comm they are at index field - 3.
    """
    out: dict[str, Any] = {}
    for proc in Path("/proc").iterdir():
        if not proc.name.isdigit():
            continue
        st = _stat_fields(proc / "stat")
        if st is None or int(st[1][3]) != session_id or not st[0].startswith(comms):
            continue
        threads = []
        for task in sorted((proc / "task").iterdir(), key=lambda p: int(p.name)):
            ts = _stat_fields(task / "stat")
            if ts is None:
                continue
            threads.append(
                {
                    "tid": int(task.name),
                    "name": ts[0],
                    "policy": POLICY.get(int(ts[1][38]), ts[1][38]),
                    "rt_priority": int(ts[1][37]),
                    "last_cpu": int(ts[1][36]),
                }
            )
        allowed = ""
        for line in (proc / "status").read_text(encoding="ascii").splitlines():
            if line.startswith("Cpus_allowed_list:"):
                allowed = line.split(":", 1)[1].strip()
        out[f"{st[0]}[{proc.name}]"] = {
            "cpus_allowed": allowed,
            "rt_threads": [t for t in threads if t["policy"] in ("FIFO", "RR")],
            "threads": len(threads),
        }
    return out


def preconditions(cell: Cell, args: argparse.Namespace) -> str | None:
    if cell.fifo:
        soft, _ = resource.getrlimit(resource.RLIMIT_RTPRIO)
        if soft != resource.RLIM_INFINITY and soft < max(args.priority, args.ecu_priority):
            return f"rtprio limit is {soft} (scripts/setup_host_sudo.sh, then log in again)"
    if cell.stress and shutil.which("stress-ng") is None:
        return "stress-ng is not installed"
    if cell.hw == "can":
        if not Path("/sys/class/net", args.can).exists():
            return f"{args.can} does not exist (sudo bash scripts/vcan_up.sh)"
        if args.capture and shutil.which("candump") is None:
            return "candump (can-utils) is not installed"
    return None


def launch_cmd(cell: Cell, args: argparse.Namespace, probe_csv: Path) -> list[str]:
    common = [
        f"update_rate:={cell.rate}",
        f"thread_priority:={args.priority if cell.fifo else 0}",
        f"loop_probe_csv:={probe_csv}",
    ]
    if args.cpu:
        common.append(f"cpu:={args.cpu}")
    if cell.hw == "mock":
        return ["ros2", "launch", "amr_bringup", "control.launch.py", "hw:=mock", *common]
    can = [
        f"host_can:={args.can}",
        f"ecu_can:={args.can}",
        f"ecu_rt_prio:={args.ecu_priority if cell.fifo else 0}",
    ]
    if args.ecu_cpu:
        can.append(f"ecu_cpu:={args.ecu_cpu}")
    return ["ros2", "launch", "amr_bringup", "can.launch.py", *can, *common]


def run_cell(cell: Cell, args: argparse.Namespace, cm: ControllerManager, raw: Path) -> dict:
    reason = preconditions(cell, args)
    if reason:
        return {"status": "not run", "reason": reason}
    d = raw / cell.name
    d.mkdir(parents=True, exist_ok=True)
    probe_csv = d / "loop_probe.csv"
    probe_csv.unlink(missing_ok=True)
    capture = cell.hw == "can" and args.capture
    procs: list[Proc] = []
    result: dict[str, Any] = {"status": "ok", "raw_dir": str(d)}
    try:
        if cell.stress:
            dur = int(args.duration + args.start_timeout + 30)
            procs.append(Proc([*STRESS_CMD, "--timeout", f"{dur}s"], d / "stress.log"))
            time.sleep(2.0)
        if capture:
            procs.append(Proc(["candump", "-L", args.can], d / "candump.log", merge_stderr=False))
        launch = Proc(launch_cmd(cell, args, probe_csv), d / "launch.log")
        procs.append(launch)
        result["launch"] = " ".join(launch.cmd)
        if not cm.wait_active("loop_probe", args.start_timeout, launch.alive):
            raise CellError("loop_probe did not become active (see launch.log)")
        if capture:
            procs.append(
                Proc(
                    [
                        sys.executable,
                        "-m",
                        "amr_bench.cmd_latency",
                        "probe",
                        "--duration",
                        str(max(1.0, args.duration - 2.0)),  # ends before the cell
                        "--seed",
                        str(args.seed),
                        "--out",
                        str(d / "steps.csv"),
                    ],
                    d / "probe.log",
                )
            )
        end = time.monotonic() + args.duration
        snapshot_at = time.monotonic() + args.duration / 2.0
        while time.monotonic() < end:
            time.sleep(min(1.0, max(0.0, end - time.monotonic())))
            if not launch.alive():
                raise CellError("the launch exited during the measurement (see launch.log)")
            if "sched" not in result and time.monotonic() >= snapshot_at:
                result["sched"] = sched_snapshot(launch.p.pid, ("ros2_control_no", "ecu_sim"))
        if not cm.deactivate("loop_probe"):
            raise CellError("could not deactivate loop_probe")
        for _ in range(100):
            if probe_csv.exists() and probe_csv.stat().st_size > 0:
                break
            time.sleep(0.1)
        else:
            raise CellError("loop_probe wrote no CSV")
    except CellError as e:
        result.update(status="failed", reason=str(e))
    finally:
        for p in reversed(procs):
            p.stop()

    if result["status"] != "ok":
        return result
    return analyze_cell(cell, result, args)


ANALYSIS_REASONS = ("SCHED_FIFO requested", "RT threads found", "loop ran at")

_HOST_ERROR = re.compile(
    r"\[(?:ERROR|FATAL)\] \[(\d+\.\d+)\] \[amr_can_hw\.CanSystem\]: on_error: ([^\x1b\n]*)"
)
_LINK_TIMEOUT = re.compile(r"\[amr_can_hw\.CanSystem\]: CAN drive on \S+, link timeout (\d+) ms")
_ECU_SUMMARY = re.compile(r"ecu_sim: (steps=[^\x1b\n]*)")


def launch_events(log: Path) -> dict[str, Any]:
    """From a can-mode launch log: the hardware interface's on_error calls (ROS log time,
    the system clock), its link timeout and the ECU simulator's exit summary."""
    text = log.read_text(encoding="utf-8", errors="replace")
    out: dict[str, Any] = {
        "host_errors": [{"t": float(t), "reason": r.strip()} for t, r in _HOST_ERROR.findall(text)]
    }
    if m := _LINK_TIMEOUT.search(text):
        out["link_timeout_ms"] = int(m.group(1))
    if found := _ECU_SUMMARY.findall(text):
        summary: dict[str, Any] = {}
        for kv in found[-1].split():
            k, _, v = kv.partition("=")
            try:
                summary[k] = float(v) if "." in v else int(v)
            except ValueError:
                summary[k] = v
        out["ecu_sim"] = summary
    return out


def analyze_cell(cell: Cell, result: dict, args: argparse.Namespace) -> dict:
    """(Re)compute every statistic of a measured cell from its raw files."""
    if result["status"] != "ok" and not result.get("reason", "").startswith(ANALYSIS_REASONS):
        return result
    result = {k: v for k, v in result.items() if k not in ("loop", "bus", "cmd_latency")}
    result.update(status="ok")
    result.pop("reason", None)
    d = Path(result["raw_dir"])
    rt = [t for proc in result.get("sched", {}).values() for t in proc["rt_threads"]]
    cm_rt = [
        t
        for name, proc in result.get("sched", {}).items()
        if name.startswith("ros2_control_no")
        for t in proc["rt_threads"]
    ]
    if cell.fifo and not cm_rt:
        result.update(status="failed", reason="SCHED_FIFO requested but not granted")
    if not cell.fifo and rt:
        result.update(status="failed", reason="RT threads found although FIFO was off")
    run = loop_jitter.read_probe_csv(d / "loop_probe.csv", cell.rate)
    result["loop"] = loop_jitter.analyze(run, args.warmup)
    p50 = result["loop"]["period_us"]["p50"]
    if abs(p50 - 1e6 / cell.rate) > 0.1e6 / cell.rate:
        result.update(status="failed", reason=f"loop ran at {1e6 / p50:.0f} Hz, not {cell.rate}")
    if cell.hw == "can" and (d / "candump.log").exists():
        # Only the measured interval: the capture also covers start-up (the enable
        # sequence sends a zero command every 10 ms) and shutdown.
        window = loop_jitter.wall_window(run, args.warmup)
        if (d / "launch.log").exists():
            result.update(launch_events(d / "launch.log"))
            trips = [e["t"] for e in result["host_errors"] if e["t"] <= window[1]]
            if trips:
                # After on_error the interface stops transmitting (fail-safe): the bus
                # statistics end there, the loop ones cover the whole interval.
                end = max(trips[0], window[0])
                result["host_trip_s"] = end - window[0]
                window = (window[0], end)
        result["bus_window_s"] = list(window)
        frames = can_log.read_log(d / "candump.log")
        result["bus"] = bus_timing.analyze(frames, args.bitrate, window)
        if (d / "steps.csv").exists():
            result["cmd_latency"] = cmd_latency.analyze(
                d / "steps.csv", d / "candump.log", args.can, window
            )
    return result


def _fmt(x: float) -> str:
    return f"{x:,.0f}" if abs(x) >= 100 else f"{x:.1f}"


def render(cells: list[Cell], results: dict[str, dict], meta: dict, figure: str | None) -> str:
    lines = [
        "# M4: controller-manager loop timing",
        "",
        "Columns in microseconds. Period: time between consecutive `update()` calls."
        " |Jitter|: |period − nominal|. Lateness: against the controller manager's fixed"
        " grid, relative to the earliest cycle (a lower bound of the wake-up latency)."
        " Overruns: periods longer than 1.5 nominal periods. Nearest-rank percentiles.",
        "",
        "| Cell | Status | Cycles | Period p50 / p99 / max | \\|Jitter\\| p99 / p99.9 / max"
        " | Lateness p99 / max | Overruns | RT threads (cm) |",
        "|---|---|---|---|---|---|---|---|",
    ]
    for c in cells:
        r = results[c.name]
        if "loop" not in r:
            lines.append(f"| {c.name} | {r['status']}: {r.get('reason', '')} | | | | | | |")
            continue
        lp = r["loop"]
        p, j, lt = lp["period_us"], lp["abs_jitter_us"], lp["lateness_us"]
        cm_rt = [
            f"{t['policy']} {t['rt_priority']}"
            for name, proc in r.get("sched", {}).items()
            if name.startswith("ros2_control_no")
            for t in proc["rt_threads"]
        ]
        status = r["status"] + (f": {r['reason']}" if r.get("reason") else "")
        if "host_trip_s" in r:
            status += f", host trip at {r['host_trip_s']:.1f} s (notes)"
        lines.append(
            f"| {c.name} | {status} | {lp['cycles']:,} | {_fmt(p['p50'])} / {_fmt(p['p99'])} /"
            f" {_fmt(p['max'])} | {_fmt(j['p99'])} / {_fmt(j['p999'])} / {_fmt(j['max'])} |"
            f" {_fmt(lt['p99'])} / {_fmt(lt['max'])} | {lp['overruns']} |"
            f" {', '.join(cm_rt) or 'none'} |"
        )
    can_rows = [c for c in cells if "bus" in results[c.name]]
    if can_rows:
        lines += [
            "",
            "## Bus side (can mode, candump on the host interface)",
            "",
            "Frames inside each cell's measured interval only (start-up and shutdown excluded)."
            " Command latency: velocity command published → first changed WHEEL_CMD on the bus"
            " (steps at random phases, seeded). ECU response: WHEEL_CMD → the ECU's WHEEL_FB"
            " echoing its counter; the ECU steps at 1 kHz on its own grid, so within a run the"
            " response mostly reflects the phase between the two loops (p50 differs from cell to"
            " cell for that reason); p99 and max show the scheduling hiccups.",
            "",
            "| Cell | Command latency p50 / p99 / max (µs), steps"
            " | ECU response p50 / p99 / max (µs) | WHEEL_CMD period p99 / max (µs)"
            " | Bus load mean / max (%) | E2E failures"
            " | Sequence gaps | ECU sim overruns / max late (µs), whole run |",
            "|---|---|---|---|---|---|---|---|",
        ]
        for c in can_rows:
            r = results[c.name]
            b = next(iter(r["bus"].values()))
            cl = r.get("cmd_latency", {}).get("latency_us")
            er = b.get("ecu_response_us")
            wp = b.get("wheel_cmd_period_us")
            bl = b.get("bus_load_pct")
            es = r.get("ecu_sim")
            lines.append(
                f"| {c.name} | "
                + (
                    f"{_fmt(cl['p50'])} / {_fmt(cl['p99'])} / {_fmt(cl['max'])}, {cl['n']}"
                    if cl
                    else "-"
                )
                + " | "
                + (f"{_fmt(er['p50'])} / {_fmt(er['p99'])} / {_fmt(er['max'])}" if er else "-")
                + " | "
                + (f"{_fmt(wp['p99'])} / {_fmt(wp['max'])}" if wp else "-")
                + " | "
                + (f"{bl['mean']:.1f} / {bl['max']:.1f}" if bl else "-")
                + f" | {b['e2e_failures']} | {b['wheel_cmd_sequence_gaps']} | "
                + (f"{es['overruns']} / {_fmt(es['max_late_us'])}" if es else "-")
                + " |"
            )
        tripped = [c for c in can_rows if "host_trip_s" in results[c.name]]
        if tripped:
            lines += ["", "Notes:", ""]
        for c in tripped:
            r = results[c.name]
            es = r.get("ecu_sim") or {}
            no_rt = "; it has no RT priority in FIFO-off cells" if not c.fifo else ""
            reason = r["host_errors"][0]["reason"] if r.get("host_errors") else "on_error"
            lines.append(
                f"- {c.name}: {reason} {r['host_trip_s']:.1f} s into the measured interval."
                + (
                    f" The ECU simulator ran {es['max_late_us'] / 1000:.0f} ms late"
                    f" ({es.get('overruns')} overrun{'s' if es.get('overruns') != 1 else ''}"
                    f" in the run){no_rt}."
                    if es.get("max_late_us")
                    else ""
                )
                + f" The host's {r.get('link_timeout_ms', '?')} ms link timeout caught the"
                " silence; the hardware interface went to its error state and stopped"
                " transmitting (the designed fail-safe; it does not recover by itself). Bus"
                " statistics cover the interval up to the trip; the loop statistics cover the"
                " whole interval, after the trip without CAN I/O."
            )
    host = meta.get("host", {})
    extra = meta.get("extra", {})
    lines += [
        "",
        f"Setup: {extra.get('duration_s')} s per cell, the first {extra.get('warmup_s')} s"
        f" discarded; controller manager on CPU {extra.get('cpu') or 'any'}"
        + (f", ECU simulator on CPU {extra.get('ecu_cpu')}" if extra.get("ecu_cpu") else "")
        + f"; FIFO priority {extra.get('priority')}; stress: `{' '.join(STRESS_CMD)}`;"
        f" kernel {host.get('kernel')} (not PREEMPT_RT), governor {host.get('governor')}.",
    ]
    if figure:
        lines += ["", f"![Period histograms]({figure})"]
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


def figure(cells: list[Cell], results: dict[str, dict], path: Path, footer: str) -> bool:
    panels = []
    for rate in sorted({c.rate for c in cells}):
        series = []
        for c in cells:
            r = results[c.name]
            if c.rate != rate or "loop" not in r or r["status"] != "ok":
                continue
            run = loop_jitter.read_probe_csv(Path(r["raw_dir"]) / "loop_probe.csv", c.rate)
            series.append(
                plots.Series(
                    label=f"FIFO {'on' if c.fifo else 'off'}, stress {'on' if c.stress else 'off'}",
                    values=loop_jitter.period_deviation_us(run),
                    color=plots.BLUE if c.fifo else plots.ORANGE,
                    dashed=c.stress,
                )
            )
        if series:
            panels.append(plots.Panel(f"{rate} Hz (period {1e6 / rate:,.0f} µs)", series))
    if not panels:
        return False
    plots.histogram_panels(
        panels,
        path,
        xlabel="period − nominal (µs)",
        ylabel="cycles (log)",
        title="Controller-manager loop period",
        footer=footer,
    )
    return True


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--hw", choices=["mock", "can"], default="mock")
    ap.add_argument("--rates", type=int, nargs="+", default=[100, 250, 500])
    ap.add_argument("--fifo", nargs="+", choices=["off", "on"], default=["off", "on"])
    ap.add_argument("--stress", nargs="+", choices=["off", "on"], default=["off", "on"])
    ap.add_argument("--duration", type=float, default=60.0, help="s per cell")
    ap.add_argument("--warmup", type=float, default=2.0, help="s discarded per cell")
    ap.add_argument("--start-timeout", type=float, default=60.0)
    ap.add_argument("--priority", type=int, default=80)
    ap.add_argument("--ecu-priority", type=int, default=85)
    ap.add_argument("--cpu", default="4", help="CPU list for the controller manager")
    ap.add_argument("--ecu-cpu", default="6")
    ap.add_argument("--can", default="vcan0")
    ap.add_argument("--bitrate", type=float, default=500_000.0)
    ap.add_argument("--capture", action="store_true", help="can mode: candump + cmd latency")
    ap.add_argument("--seed", type=int, default=1, help="command-latency step timing")
    ap.add_argument("--out", type=Path, required=True, help="results/<name> (no suffix)")
    ap.add_argument("--raw", type=Path, help="default: results/raw/<name>")
    ap.add_argument("--repo", type=Path, default=Path.cwd())
    ap.add_argument(
        "--reanalyze",
        action="store_true",
        help="recompute the tables of an earlier run of --out from its raw files",
    )
    args = ap.parse_args(argv)
    if args.reanalyze:
        return reanalyze(args, argv)

    cells = [
        Cell(args.hw, rate, fifo == "on", stress == "on")
        for rate in args.rates
        for fifo in args.fifo
        for stress in args.stress
    ]
    raw = args.raw or args.out.parent / "raw" / args.out.name
    est = len(cells) * (args.duration + 20.0)
    print(f"run_m4: {len(cells)} cells, about {est / 60:.0f} min", flush=True)

    others = subprocess.run(
        ["pgrep", "-c", "-f", "ros2_control_node|gzserver|ign gazebo"],
        capture_output=True,
        text=True,
        check=False,
    ).stdout.strip()
    load_at_start = os.getloadavg()
    cm = ControllerManager()
    results: dict[str, dict] = {}
    try:
        for c in cells:
            print(f"run_m4: {c.name} ...", flush=True)
            results[c.name] = run_cell(c, args, cm, raw)
            r = results[c.name]
            detail = r.get("reason", "")
            if "loop" in r:
                lp = r["loop"]
                detail = (
                    f"period p99 {lp['period_us']['p99']:.0f} us, max {lp['period_us']['max']:.0f}"
                    f" us, overruns {lp['overruns']} {detail}"
                )
            print(f"run_m4: {c.name}: {r['status']} {detail}", flush=True)
    finally:
        cm.close()

    configs = [
        args.repo / "ros2_ws/src/amr_bringup/config/controllers.yaml",
        args.repo / "ros2_ws/src/amr_bringup/config/can_hardware.yaml",
        args.repo / "ros2_ws/src/amr_ecu_sim/config/ecu_sim.yaml",
    ]
    meta = metadata.collect(
        args.repo,
        ["python3", "-m", "amr_bench.run_m4", *(sys.argv[1:] if argv is None else argv)],
        configs=[p for p in configs if p.exists()],
        seed=args.seed if args.capture else None,
        extra={
            "duration_s": args.duration,
            "warmup_s": args.warmup,
            "cpu": args.cpu,
            "ecu_cpu": args.ecu_cpu if args.hw == "can" else None,
            "priority": args.priority,
            "ecu_priority": args.ecu_priority,
            "rtprio_limit": resource.getrlimit(resource.RLIMIT_RTPRIO)[0],
            "stress_cmd": STRESS_CMD,
            "other_ros_or_sim_processes_at_start": others,
            "loadavg_at_start": load_at_start,
            "cells": {c.name: results[c.name] for c in cells},
        },
    )
    return write_outputs(cells, results, meta, args)


def write_outputs(cells: list[Cell], results: dict[str, dict], meta: dict, args) -> int:
    out_md = args.out.with_suffix(".md")
    png = args.out.with_name(args.out.name + "_period_hist.png")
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
    has_fig = figure(cells, results, png, footer)
    text = render(cells, results, meta, png.name if has_fig else None)
    out_md.parent.mkdir(parents=True, exist_ok=True)
    out_md.write_text(text, encoding="utf-8")
    metadata.write(meta, args.out.with_suffix(".meta.json"))
    print(text, end="")
    return 0 if all(results[c.name]["status"] != "failed" for c in cells) else 1


def cell_from_name(name: str) -> Cell:
    hw, rate, fifo, stress = name.split("_")
    return Cell(hw, int(rate.removesuffix("hz")), fifo.endswith("on"), stress.endswith("on"))


def reanalyze(args: argparse.Namespace, argv: list[str] | None) -> int:
    """Rebuild the tables of an earlier run from its raw files and metadata. The new
    metadata names this command and commit and keeps the original run's under
    extra.reanalysis_of."""
    old = json.loads(args.out.with_suffix(".meta.json").read_text(encoding="utf-8"))
    extra = dict(old["extra"])
    args.warmup = extra.get("warmup_s", args.warmup)
    cells = [cell_from_name(n) for n in extra["cells"]]
    results = {c.name: analyze_cell(c, extra["cells"][c.name], args) for c in cells}
    extra["cells"] = results
    # A reanalysis of a reanalysis still names the run that measured.
    extra["reanalysis_of"] = extra.get("reanalysis_of") or {
        k: old.get(k) for k in ("command", "git", "timestamp_utc", "host", "seed")
    }
    meta = metadata.collect(
        args.repo,
        ["python3", "-m", "amr_bench.run_m4", *(sys.argv[1:] if argv is None else argv)],
        configs=[],
        seed=old.get("seed"),
        extra=extra,
    )
    meta["configs"] = {
        metadata.repo_relative(k, args.repo): v for k, v in old.get("configs", {}).items()
    }
    meta["host"] = old.get("host", meta["host"])
    return write_outputs(cells, results, meta, args)


if __name__ == "__main__":
    sys.exit(main())
