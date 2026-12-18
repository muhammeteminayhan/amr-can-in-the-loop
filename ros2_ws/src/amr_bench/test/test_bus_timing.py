import pytest

from amr_bench.bus_timing import analyze, analyze_interface, bus_load_windows, ecu_response_times
from amr_bench.can_log import Frame, e2e_crc, frame_bits


def frame(t, can_id, counter, hi=0, n=8, iface="vcan0"):
    data = bytearray(n)
    data[1] = (counter & 0x0F) | ((hi & 0x0F) << 4)
    for i in range(2, n):
        data[i] = (i * 37 + counter) & 0xFF
    data[0] = e2e_crc(can_id, bytes(data))
    return Frame(t, iface, can_id, bytes(data))


def traffic(n_cmds=200, skip_fb=(), skip_cmd=(), ignored=()):
    """WHEEL_CMD every 10 ms; the ECU answers 0.8 ms later and again (periodic) 5 ms
    later, both echoing the last command it accepted."""
    frames = []
    accepted = None
    for k in range(n_cmds):
        t = 10.0 + 0.01 * k
        c = k % 16
        if k not in skip_cmd:
            frames.append(frame(t, 0x100, c, n=6))
            if k not in ignored:
                accepted = c
                if k not in skip_fb:
                    frames.append(frame(t + 0.0008, 0x180, k % 16, hi=c))
        if accepted is not None:
            frames.append(frame(t + 0.005, 0x180, (k + 8) % 16, hi=accepted))
    return sorted(frames, key=lambda f: f.t)


def test_response_times_match_the_echo():
    resp, unmatched = ecu_response_times(traffic())
    assert unmatched == 0
    assert len(resp) == 200
    assert all(r == pytest.approx(0.0008) for r in resp)


def test_missing_feedback_falls_back_to_the_periodic_echo():
    resp, unmatched = ecu_response_times(traffic(skip_fb={50}))
    assert unmatched == 0
    assert max(resp) == pytest.approx(0.005)


def test_a_command_the_ecu_never_echoes_is_unmatched():
    resp, unmatched = ecu_response_times(traffic(ignored={50, 51}))
    assert unmatched == 2
    assert len(resp) == 198


def test_analysis_counts_gaps_failures_and_load():
    frames = traffic(skip_cmd={20})
    bad = frame(10.5, 0x200, 3)
    frames.append(Frame(bad.t, bad.iface, bad.can_id, bytes([bad.data[0] ^ 1]) + bad.data[1:]))
    frames.sort(key=lambda f: f.t)
    r = analyze_interface(frames, 500_000.0)
    assert r["wheel_cmd_sequence_gaps"] == 1
    assert r["e2e_failures"] == 1
    assert r["wheel_cmd_period_us"]["p50"] == pytest.approx(10_000)
    assert r["wheel_cmd_period_us"]["max"] == pytest.approx(20_000)
    expected = sum(frame_bits(f.can_id, f.data) for f in frames if f.t < frames[0].t + 1.0)
    assert r["bus_load_pct"]["windows"] == 1
    assert r["bus_load_pct"]["mean"] == pytest.approx(100.0 * expected / 500_000.0)


def test_bus_load_only_complete_windows():
    frames = [Frame(0.1 * k, "vcan0", 0x100, b"\x00" * 8) for k in range(25)]
    loads = bus_load_windows(frames, 500_000.0)
    assert len(loads) == 2  # 0..1 s and 1..2 s; 2.0..2.4 s is partial


def test_a_window_keeps_start_up_out():
    frames = traffic(n_cmds=300, skip_cmd={5, 6, 7})  # a 40 ms gap before the window
    whole = analyze(frames)["vcan0"]
    assert whole["wheel_cmd_period_us"]["max"] == pytest.approx(40_000)
    inside = analyze(frames, window=(10.5, 12.99))["vcan0"]
    assert inside["wheel_cmd_period_us"]["max"] == pytest.approx(10_000)
    assert inside["wheel_cmd_sequence_gaps"] == 0
