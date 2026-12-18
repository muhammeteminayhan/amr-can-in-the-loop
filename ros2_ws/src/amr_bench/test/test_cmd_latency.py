import pytest

from amr_bench.can_log import Frame, e2e_crc
from amr_bench.cmd_latency import step_latencies


def wheel_cmd(t, left_rad_s, counter=0):
    raw = int(round(left_rad_s / 0.001))
    data = bytearray(6)
    data[1] = counter & 0x0F
    data[2:4] = raw.to_bytes(2, "little", signed=True)
    data[4:6] = raw.to_bytes(2, "little", signed=True)
    data[0] = e2e_crc(0x100, bytes(data))
    return Frame(t, "vcan0", 0x100, bytes(data))


def test_latency_to_the_first_changed_frame():
    frames = [wheel_cmd(0.9 + 0.01 * k, 2.667, k) for k in range(11)]  # up to 1.000
    frames += [wheel_cmd(1.004, 2.667, 11), wheel_cmd(1.014, 2.8, 12), wheel_cmd(1.024, 2.9, 13)]
    lat, skipped = step_latencies([1.001], frames)
    assert skipped == 0
    assert lat == [pytest.approx(0.013)]


def test_unsteady_or_unanswered_steps_are_skipped():
    ramp = [wheel_cmd(0.9 + 0.01 * k, 1.0 + 0.1 * k, k) for k in range(20)]
    lat, skipped = step_latencies([1.001], ramp)
    assert (lat, skipped) == ([], 1)
    flat = [wheel_cmd(0.9 + 0.01 * k, 1.0, k) for k in range(20)]
    lat, skipped = step_latencies([1.001, 5.0], flat)
    assert (lat, skipped) == ([], 2)
