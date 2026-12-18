import hashlib
from pathlib import Path

import pytest

from amr_bench.nav_client import load_goals
from amr_bench.nav_scenario import GOAL_SETS, LockError, launch_problems, verify_lock


def test_committed_test_goals_match_their_lock():
    path = GOAL_SETS["test"]
    assert verify_lock(path) == hashlib.sha256(path.read_bytes()).hexdigest()
    assert len(load_goals(path)) == 6
    assert verify_lock(GOAL_SETS["tuning"]) is None  # tuning goals are not locked


def test_changed_goals_are_refused(tmp_path: Path):
    goals = tmp_path / "g.yaml"
    goals.write_text("goals:\n  - {name: a, x: 1, y: 0, yaw: 0}\n")
    (tmp_path / "g.lock").write_text(hashlib.sha256(goals.read_bytes()).hexdigest() + "  g.yaml\n")
    assert verify_lock(goals)
    goals.write_text("goals:\n  - {name: a, x: 2, y: 0, yaw: 0}\n")
    with pytest.raises(LockError):
        verify_lock(goals)


def test_tuning_and_test_goals_differ():
    test = {(g.x, g.y) for g in load_goals(GOAL_SETS["test"])}
    tuning = {(g.x, g.y) for g in load_goals(GOAL_SETS["tuning"])}
    assert not test & tuning


def test_launch_problems_split_at_shutdown(tmp_path: Path):
    log = tmp_path / "launch.log"
    log.write_text(
        "[ERROR] [amcl-3]: process has died [pid 1, exit code -6, cmd 'amcl']\n"
        "[ERROR] [x-4]: process has died [pid 2, exit code -2, cmd 'x']\n"
        "[WARNING] [launch]: user interrupted with ctrl-c (SIGINT)\n"
        "[ERROR] [collision_monitor-18]: process has died [pid 3, exit code -11, cmd 'cm']\n"
        "[ERROR] [y-5]: process has died [pid 4, exit code -15, cmd 'y']\n"
    )
    during, shutdown = launch_problems(log)
    assert len(during) == 1 and "amcl" in during[0]
    assert len(shutdown) == 1 and "collision_monitor" in shutdown[0]
    assert launch_problems(tmp_path / "missing.log") == ([], [])
