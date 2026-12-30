import json
import subprocess
from pathlib import Path

from amr_bench import metadata


def _git(repo: Path, *args: str) -> None:
    subprocess.run(["git", *args], cwd=repo, check=True, capture_output=True)


def test_collect_records_commit_config_hash_and_seed(tmp_path: Path) -> None:
    _git(tmp_path, "init", "-q")
    _git(
        tmp_path,
        "-c",
        "user.name=t",
        "-c",
        "user.email=t@example.com",
        "commit",
        "-q",
        "--allow-empty",
        "-m",
        "init",
    )
    cfg = tmp_path / "scenario.yaml"
    cfg.write_text("drop_rate: 0.05\n", encoding="utf-8")

    meta = metadata.collect(tmp_path, ["bench", "--rate", "100"], configs=[cfg], seed=7)

    assert meta["command"] == "bench --rate 100"
    assert len(meta["git"]["commit"]) == 40
    assert meta["git"]["dirty"] is False
    assert meta["seed"] == 7
    assert meta["configs"]["scenario.yaml"] == metadata.file_sha256(cfg)  # repo-relative
    assert meta["host"]["kernel"]
    assert set(meta["host"]["power_limit_w"]) == {"package_mmio", "package_msr"}


def test_write_and_footer_roundtrip(tmp_path: Path) -> None:
    meta = {
        "command": "make bench",
        "timestamp_utc": "2026-12-18T00:00:00+00:00",
        "git": {"commit": "0123456789abcdef0123", "dirty": True},
        "host": {"kernel": "6.8.0", "governor": "powersave"},
        "seed": 3,
    }
    out = tmp_path / "results" / "meta.json"
    metadata.write(meta, out)
    assert json.loads(out.read_text(encoding="utf-8"))["seed"] == 3
    footer = metadata.markdown_footer(meta)
    assert "`0123456789ab`" in footer
    assert "dirty tree" in footer
    assert "seed 3" in footer


def test_git_info_outside_repo_is_none(tmp_path: Path) -> None:
    info = metadata.git_info(tmp_path / "nope")
    assert info["commit"] is None
