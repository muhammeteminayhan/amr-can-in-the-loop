"""Cross-check the generated C codec against the DBC with cantools.

1. dump_frames (C++ -> generated C) prints one frame of each message in candump -L
   format; cantools decodes them and every signal must match.
2. Recorded candump logs in test/fixtures/ (captured from the ECU simulator on vcan)
   decode without errors and pass the E2E CRC.
"""

import os
import re
import subprocess
from pathlib import Path

import pytest

cantools = pytest.importorskip("cantools")

DBC = Path(os.environ.get("AMR_DBC", Path(__file__).parents[1] / "dbc" / "amr.dbc"))
FIXTURES = Path(os.environ.get("AMR_FIXTURES", Path(__file__).parent / "fixtures"))
LINE = re.compile(r"^\((?P<t>[0-9.]+)\)\s+(?P<iface>\S+)\s+(?P<id>[0-9A-F]{3})#(?P<data>[0-9A-F]*)")


def crc8_sae_j1850(data: bytes) -> int:
    crc = 0xFF
    for b in data:
        crc ^= b
        for _ in range(8):
            crc = ((crc << 1) ^ 0x1D) & 0xFF if crc & 0x80 else (crc << 1) & 0xFF
    return crc ^ 0xFF


def e2e_crc(can_id: int, payload: bytes) -> int:
    return crc8_sae_j1850(bytes([can_id & 0xFF, (can_id >> 8) & 0xFF]) + payload[1:])


def parse(text: str):
    for line in text.splitlines():
        m = LINE.match(line.strip())
        if m:
            yield float(m["t"]), int(m["id"], 16), bytes.fromhex(m["data"])


@pytest.fixture(scope="module")
def db():
    return cantools.database.load_file(str(DBC))


def test_crc_check_value():
    assert crc8_sae_j1850(b"123456789") == 0x4B


def test_dbc_ids_unique_and_estop_highest_priority(db):
    ids = [m.frame_id for m in db.messages]
    assert len(ids) == len(set(ids))
    assert min(ids) == db.get_message_by_name("ESTOP_CMD").frame_id
    assert all(not m.is_extended_frame and m.frame_id <= 0x7FF for m in db.messages)


@pytest.mark.skipif("AMR_DUMP_FRAMES" not in os.environ, reason="needs the built dump_frames")
def test_generated_c_matches_dbc(db):
    out = subprocess.run(
        [os.environ["AMR_DUMP_FRAMES"]], capture_output=True, text=True, check=True
    ).stdout
    frames = {can_id: data for _, can_id, data in parse(out)}
    assert len(frames) == len(db.messages)

    def dec(name):
        msg = db.get_message_by_name(name)
        data = frames[msg.frame_id]
        assert data[0] == e2e_crc(msg.frame_id, data), name
        return msg.decode(data, decode_choices=False)

    assert dec("ESTOP_CMD") == {
        "Crc": frames[0x010][0],
        "Counter": 3,
        "EstopActive": 1,
        "ResetRequest": 0,
        "Source": 1,
    }
    wc = dec("WHEEL_CMD")
    assert wc["Counter"] == 6
    assert wc["LeftVelCmd"] == pytest.approx(1.234, abs=1e-3)
    assert wc["RightVelCmd"] == pytest.approx(-5.678, abs=1e-3)
    fb = dec("WHEEL_FB")
    assert (fb["CmdCounterEcho"], fb["LeftTicks"], fb["RightTicks"], fb["SampleTime"]) == (
        9,
        65530,
        12,
        40000,
    )
    st = dec("ECU_STATUS")
    assert st["EcuState"] == 2 and st["StatusFlags"] == 0x22
    assert st["LeftDuty"] == pytest.approx(0.5) and st["RightDuty"] == pytest.approx(-0.25)
    assert dec("ECU_FAULT")["FaultCode"] == 1
    assert dec("MODE_REQ")["Request"] == 1
    assert dec("HB_HOST")["HostState"] == 2
    assert dec("HB_ECU")["EcuState"] == 1


def test_recorded_candump_logs_decode(db):
    logs = sorted(FIXTURES.glob("*.log"))
    if not logs:
        pytest.skip("no recorded candump fixture yet")
    known = {m.frame_id: m for m in db.messages}
    for log in logs:
        n = 0
        for _, can_id, data in parse(log.read_text(encoding="ascii")):
            if can_id not in known:
                continue
            msg = known[can_id]
            assert len(data) == msg.length, (log.name, hex(can_id))
            assert data[0] == e2e_crc(can_id, data), (log.name, hex(can_id))
            msg.decode(data)
            n += 1
        assert n > 0, log.name
