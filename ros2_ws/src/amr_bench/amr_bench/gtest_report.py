"""Run gtest binaries and tabulate their results and recorded properties.

Used for simulated-time results (e.g. the FMEA tests in amr_fmea_tests): the numbers
in the table come from this run of these binaries, with the run's metadata.

    python3 -m amr_bench.gtest_report --run build/amr_fmea_tests/test_faults \\
        --run build/amr_fmea_tests/test_estop --title "FMEA tests" --out results/fmea_sim.md
"""

from __future__ import annotations

import argparse
import subprocess
import sys
import tempfile
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

from amr_bench import metadata

_SKIP_ATTRS = {
    "name",
    "status",
    "result",
    "time",
    "timestamp",
    "classname",
    "file",
    "line",
    "value_param",
    "type_param",
}


@dataclass
class Case:
    suite: str
    name: str
    param: str
    passed: bool
    skipped: bool
    properties: dict[str, str] = field(default_factory=dict)


def parse_xml(text: str) -> list[Case]:
    """Test cases from a gtest XML report (properties as attributes or <property>)."""
    root = ET.fromstring(text)
    cases = []
    for tc in root.iter("testcase"):
        props = {k: v for k, v in tc.attrib.items() if k not in _SKIP_ATTRS}
        props.update({p.get("name"): p.get("value") for p in tc.iter("property")})
        failed = tc.find("failure") is not None or tc.find("error") is not None
        skipped = tc.get("result") == "skipped" or tc.find("skipped") is not None
        cases.append(
            Case(
                suite=tc.get("classname", ""),
                name=tc.get("name", ""),
                param=tc.get("value_param", ""),
                passed=not failed and not skipped,
                skipped=skipped,
                properties=props,
            )
        )
    return cases


def run_binary(binary: Path) -> tuple[list[Case], int]:
    with tempfile.TemporaryDirectory() as tmp:
        out = Path(tmp) / "report.xml"
        proc = subprocess.run(
            [str(binary), f"--gtest_output=xml:{out}"],
            capture_output=True,
            text=True,
            check=False,
        )
        if not out.exists():
            raise RuntimeError(f"{binary} wrote no report:\n{proc.stdout}\n{proc.stderr}")
        return parse_xml(out.read_text(encoding="utf-8")), proc.returncode


def render(title: str, cases: list[Case], meta: dict) -> str:
    lines = [f"# {title}", ""]
    failed = [c for c in cases if not c.passed and not c.skipped]
    lines.append(
        f"{len(cases)} tests, {len(failed)} failed, {sum(c.skipped for c in cases)} skipped."
    )
    lines += ["", "| Test | Param | Result | Recorded values |", "|---|---|---|---|"]
    for c in cases:
        result = "pass" if c.passed else ("skipped" if c.skipped else "**FAIL**")
        values = ", ".join(f"{k} = {v}" for k, v in sorted(c.properties.items())) or "-"
        lines.append(f"| {c.suite}.{c.name} | {c.param or '-'} | {result} | {values} |")
    lines += ["", metadata.markdown_footer(meta), ""]
    return "\n".join(lines)


def main(argv: list[str] | None = None) -> int:
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--run", action="append", type=Path, required=True, help="gtest binary")
    ap.add_argument("--title", default="Test results")
    ap.add_argument("--config", action="append", type=Path, default=[], help="hashed input")
    ap.add_argument("--out", type=Path)
    ap.add_argument("--repo", type=Path, default=Path.cwd())
    args = ap.parse_args(argv)

    cases: list[Case] = []
    worst_rc = 0
    for binary in args.run:
        found, rc = run_binary(binary)
        cases += found
        worst_rc = max(worst_rc, rc)
    meta = metadata.collect(
        args.repo,
        ["python3", "-m", "amr_bench.gtest_report", *(argv if argv is not None else sys.argv[1:])],
        configs=[*args.run, *args.config],
        extra={"failed": [f"{c.suite}.{c.name}" for c in cases if not c.passed and not c.skipped]},
    )
    text = render(args.title, cases, meta)
    if args.out:
        args.out.parent.mkdir(parents=True, exist_ok=True)
        args.out.write_text(text, encoding="utf-8")
        metadata.write(meta, args.out.with_suffix(".meta.json"))
    print(text, end="")
    return worst_rc


if __name__ == "__main__":
    sys.exit(main())
