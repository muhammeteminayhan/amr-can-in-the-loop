"""can_fixture refuses to record without its preconditions (the session itself needs
vcan0 and the built stack: it is run by hand, see the module docstring)."""

from amr_bench import can_fixture


def test_main_refuses_a_missing_interface(tmp_path, capsys):
    out = tmp_path / "fixtures" / "session.log"
    rc = can_fixture.main(["--out", str(out), "--can", "nocan9", "--work", str(tmp_path / "w")])
    assert rc == 2
    assert not out.exists()
    err = capsys.readouterr().err
    assert "nocan9 is not up" in err or "candump" in err
