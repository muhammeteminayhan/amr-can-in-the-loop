from pathlib import Path

import pytest

from amr_bench import busload

DBC = Path(__file__).parents[2] / "amr_can_protocol" / "dbc" / "amr.dbc"


def test_frame_bits_known_values():
    # Davis et al. 2007: 8-byte standard frame is at most 135 bits, 0-byte 55.
    assert busload.frame_bits_worst(8) == 135
    assert busload.frame_bits_worst(0) == 55
    assert busload.frame_bits_best(8) == 111
    assert busload.frame_bits_worst(8, extended=True) == 160


def test_load_grows_with_controller_rate():
    cantools = pytest.importorskip("cantools")
    db = cantools.database.load_file(str(DBC))
    loads = [
        busload.load_percent(busload.rows_for(db, r, estop_active=True), 500_000)
        for r in (100, 250, 500)
    ]
    assert loads[0] < loads[1] < loads[2] < 100.0
    # WHEEL_CMD (6 B) + WHEEL_FB (8 B) at 500 Hz alone: (115 + 135) * 500 / 500k = 25 %
    rows = busload.rows_for(db, 500, estop_active=False)
    cmd_fb = sum(r.kbit_s() for r in rows if r.name in ("WHEEL_CMD", "WHEEL_FB"))
    assert cmd_fb == pytest.approx(125.0)
