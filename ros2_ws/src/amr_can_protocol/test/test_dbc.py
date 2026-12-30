"""Cross-check the generated C codec against the DBC with cantools.

1. dump_frames (C++ -> generated C) prints one frame of each message in candump -L
   format; cantools decodes them and every signal must match.
2. Recorded candump logs in test/fixtures/ (captured from the ECU simulator on vcan)
   decode without errors and pass the E2E CRC.
3. The recorded session ecu_session.log (host stack + ECU simulator + e-stop node on
   vcan0, amr_bench.can_fixture; provenance in ecu_session.meta.json) follows the
   protocol: counters, the state machine and the cause of every transition, feedback
   echo, speed tracking and the controlled stop after the e-stop.
"""

import itertools
import math
import os
import re
import subprocess
from pathlib import Path

import pytest

cantools = pytest.importorskip("cantools")

DBC = Path(os.environ.get("AMR_DBC", Path(__file__).parents[1] / "dbc" / "amr.dbc"))
FIXTURES = Path(os.environ.get("AMR_FIXTURES", Path(__file__).parent / "fixtures"))
SESSION = FIXTURES / "ecu_session.log"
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


# The recorded session. Constants as in ecu_sim.yaml when it was recorded (its hash is
# in ecu_session.meta.json): they are what the log is checked against, not read here.
BOOT, READY, ENABLED, ESTOP = 0, 1, 2, 4
ENABLE, DISABLE = 1, 2
ECU_TX = {"WHEEL_FB", "ECU_STATUS", "HB_ECU", "ECU_FAULT"}
STATUS_PERIOD_S = 0.050
ENCODER_CPR = 16384
STOP_SPEED = 0.3  # rad/s, stop_speed_threshold
STOP_MAX_TIME_S = 1.5
NEW_SEQUENCE_AFTER_S = 1.0  # a sender silent this long may start its counter again
TICK_S = 0.010  # the 10 ms loop both host-side senders run in


@pytest.fixture(scope="module")
def session(db):
    if not SESSION.exists():
        pytest.skip("no recorded session yet")
    known = {m.frame_id: m for m in db.messages}
    return [
        (t, known[i].name, known[i].decode(d, decode_choices=False))
        for t, i, d in parse(SESSION.read_text(encoding="ascii"))
        if i in known
    ]


def frames_of(session, name):
    return [(t, v) for t, n, v in session if n == name]


def transitions(session, name="ECU_STATUS"):
    """(time, from, to) of every EcuState change seen in `name`."""
    out, prev = [], None
    for t, v in frames_of(session, name):
        if prev is not None and v["EcuState"] != prev:
            out.append((t, prev, v["EcuState"]))
        prev = v["EcuState"]
    return out


def last_before(session, name, t):
    before = [(tf, v) for tf, v in frames_of(session, name) if tf < t]
    assert before, f"no {name} before {t}"
    return before[-1]


def wheel_speeds(session):
    """(time, left, right) in rad/s from consecutive WHEEL_FB tick counters."""
    fb = frames_of(session, "WHEEL_FB")
    out = []
    for (_, a), (t, b) in itertools.pairwise(fb):
        dt = ((b["SampleTime"] - a["SampleTime"]) % 65536) * 1e-4
        if dt <= 0:
            continue
        w = [
            ((b[k] - a[k] + 32768) % 65536 - 32768) * 2 * math.pi / ENCODER_CPR / dt
            for k in ("LeftTicks", "RightTicks")
        ]
        out.append((t, w[0], w[1]))
    return out


def test_session_counters_are_consecutive(session):
    """Every sender's counter steps by one. The ECU's never restart; a host-side sender
    that was silent for a while may start a new sequence at 0. The host does this when
    its drive is configured again after the e-stop; the ECU takes it as a new host
    session (silent longer than the heartbeat timeout), not as sequence errors."""
    last = {}
    for t, name, v in session:
        if name in last:
            t_prev, c_prev = last[name]
            step = (v["Counter"] - c_prev) % 16
            restart = (
                name not in ECU_TX and t - t_prev >= NEW_SEQUENCE_AFTER_S and v["Counter"] == 0
            )
            assert step == 1 or restart, (name, round(t - session[0][0], 3), c_prev, v["Counter"])
        last[name] = (t, v["Counter"])


def test_session_ecu_counts_no_errors(session):
    # Clean bus, and the host's counter restart after the e-stop is a new session: no
    # sequence error (the recording before that fix, at d439435, showed 3 here).
    status = frames_of(session, "ECU_STATUS")
    assert all(v["RxSeqErrors"] == 0 and v["RxCrcErrors"] == 0 for _, v in status)


def test_session_every_enable_is_accepted_at_once(session):
    """One MODE_REQ ENABLE per READY -> ENABLED: none is rejected and repeated."""
    t_prev = session[0][0]
    for t, old, new in transitions(session):
        if (old, new) == (READY, ENABLED):
            enables = [
                tf
                for tf, v in frames_of(session, "MODE_REQ")
                if t_prev <= tf < t and v["Request"] == ENABLE
            ]
            assert len(enables) == 1, enables
        t_prev = t


def intervals(times, max_gap_s=0.2):
    """Intervals between consecutive frames, without the gaps between sessions."""
    return [b - a for a, b in itertools.pairwise(times) if b - a < max_gap_s]


def test_session_periodic_host_frames_keep_their_period(session):
    """HB_HOST (ros2_control's 10 ms write() cycle) and the ESTOP_CMD repeat (the e-stop
    node's 10 ms timer) every 50 ms, not every 50 or 60 (TxSchedule). The few other
    intervals sit next to an activation, whose lifecycle callback sends the heartbeat
    outside the write() cycle, or follow the first e-stop frame, sent between two ticks;
    the grid stays, so none is off by more than one tick."""
    hb = [t for t, _ in frames_of(session, "HB_HOST")]
    repeats = [t for t, v in frames_of(session, "ESTOP_CMD") if v["EstopActive"]]
    for name, times in (("HB_HOST", hb), ("ESTOP_CMD", repeats)):
        dts = intervals(times)
        assert len(dts) > 20, name
        assert all(abs(dt - 0.050) <= TICK_S for dt in dts), (name, min(dts), max(dts))
        on_time = [dt for dt in dts if abs(dt - 0.050) <= 0.001]
        assert len(on_time) >= 0.95 * len(dts), (name, len(on_time), len(dts))
        assert sum(dts) / len(dts) == pytest.approx(0.050, abs=0.001), name


def test_session_state_sequence(session):
    expected = [BOOT, READY, ENABLED, ESTOP, READY, ENABLED, READY]
    for name in ("ECU_STATUS", "HB_ECU"):
        seen = [frames_of(session, name)[0][1]["EcuState"]]
        seen += [to for _, _, to in transitions(session, name)]
        assert seen == expected, name


def test_session_every_transition_has_its_cause(session):
    for t, old, new in transitions(session):
        if old == BOOT:
            continue  # boot time only
        if new == ENABLED:
            tc, cause = last_before(session, "MODE_REQ", t)
            assert cause["Request"] == ENABLE
        elif new == ESTOP:
            tc, cause = last_before(session, "ESTOP_CMD", t)
            assert cause["EstopActive"] == 1
        elif old == ESTOP:
            tc, cause = last_before(session, "ESTOP_CMD", t)
            assert (cause["EstopActive"], cause["ResetRequest"]) == (0, 1)
        else:
            assert (old, new) == (ENABLED, READY)
            tc, cause = last_before(session, "MODE_REQ", t)
            assert cause["Request"] == DISABLE
        # Seen in the next periodic status frame (+ one 10 ms command period).
        assert t - tc <= STATUS_PERIOD_S + 0.010, (old, new, t - tc)


def test_session_estop_is_reported_at_once(session):
    t_estop = next(t for t, v in frames_of(session, "ESTOP_CMD") if v["EstopActive"])
    faults = frames_of(session, "ECU_FAULT")
    assert len(faults) == 1
    t_fault, fault = faults[0]
    assert fault["EcuState"] == ESTOP
    assert 0 < t_fault - t_estop <= 0.010  # event frame, not the 50 ms status


def test_session_feedback_echoes_the_latest_command(session):
    latest = None
    n = 0
    for _, name, v in session:
        if name == "WHEEL_CMD":
            latest = v["Counter"]
        elif name == "WHEEL_FB" and latest is not None:
            assert v["CmdCounterEcho"] == latest
            n += 1
    assert n > 100


def test_session_wheels_track_the_command_then_stop_after_the_estop(session):
    t_estop = next(t for t, v in frames_of(session, "ESTOP_CMD") if v["EstopActive"])
    t_release = next(t for t, v in frames_of(session, "ESTOP_CMD") if v["ResetRequest"])
    speeds = wheel_speeds(session)

    # Last 0.5 s before the e-stop: both wheels at the commanded speed (the plant's
    # right motor is 3 % weaker; the ECU's PI hides it).
    _, cmd = last_before(session, "WHEEL_CMD", t_estop)
    assert cmd["LeftVelCmd"] == pytest.approx(cmd["RightVelCmd"]) and cmd["LeftVelCmd"] > 5.0
    window = [s for s in speeds if t_estop - 0.5 <= s[0] < t_estop]
    for wheel in (1, 2):
        mean = sum(s[wheel] for s in window) / len(window)
        assert mean == pytest.approx(cmd["LeftVelCmd"], rel=0.02), wheel

    # Controlled stop: below the stop threshold within stop_max_time and held there
    # until the release, which is sent only at standstill.
    stopped = next(
        s[0] for s in speeds if s[0] > t_estop and max(abs(s[1]), abs(s[2])) < STOP_SPEED
    )
    assert stopped - t_estop <= STOP_MAX_TIME_S
    held = [s for s in speeds if stopped <= s[0] <= t_release]
    assert held and all(max(abs(s[1]), abs(s[2])) < STOP_SPEED for s in held)
    assert all(s[1] == 0 and s[2] == 0 for s in held if s[0] >= t_release - 0.2)
