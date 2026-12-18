import pytest

from amr_bench.loop_jitter import analyze, read_probe_csv, wall_window

T_NS = 10_000_000  # 100 Hz


def write_probe(path, mono, rate=100, dropped=0):
    lines = [f"# loop_probe samples; update_rate_hz={rate} dropped={dropped}"]
    lines.append("mono_ns,cm_time_ns,period_ns")
    lines += [f"{t},{t},{T_NS}" for t in mono]
    path.write_text("\n".join(lines) + "\n", encoding="ascii")


def test_reads_header_and_samples(tmp_path):
    p = tmp_path / "probe.csv"
    write_probe(p, [1, 2, 3], rate=250, dropped=4)
    run = read_probe_csv(p)
    assert run.update_rate_hz == 250
    assert run.dropped == 4
    assert run.mono_ns == [1, 2, 3]


def test_rejects_other_files(tmp_path):
    p = tmp_path / "x.csv"
    p.write_text("a,b\n1,2\n", encoding="ascii")
    with pytest.raises(ValueError):
        read_probe_csv(p)


def test_period_lateness_and_overruns(tmp_path):
    # 3 s on a 100 Hz grid with base latency 50 us; one cycle 3 ms late, one 7 ms late
    # (an overrun: 17 ms period, then the catch-up cycle runs early).
    t0 = 5_000_000_000
    late = {150: 3_000_000, 200: 7_000_000}
    mono = [t0 + k * T_NS + 50_000 + late.get(k, 0) for k in range(300)]
    p = tmp_path / "probe.csv"
    write_probe(p, mono)
    r = analyze(read_probe_csv(p), warmup_s=1.0)
    assert r["cycles"] == 199  # samples 100..299 after the 1 s warm-up
    assert r["period_us"]["max"] == pytest.approx(17_000)
    assert r["period_us"]["min"] == pytest.approx(3_000)
    assert r["period_us"]["p50"] == pytest.approx(10_000)
    assert r["lateness_us"]["max"] == pytest.approx(7_000)
    assert r["lateness_us"]["min"] == pytest.approx(0.0)  # relative to the earliest sample
    assert r["overruns"] == 1
    assert r["abs_jitter_us"]["max"] == pytest.approx(7_000)


def test_needs_samples_after_warmup(tmp_path):
    p = tmp_path / "probe.csv"
    write_probe(p, [0, T_NS, 2 * T_NS, 3 * T_NS])
    with pytest.raises(ValueError):
        analyze(read_probe_csv(p), warmup_s=1.0)


def test_wall_window_is_on_the_controller_manager_clock(tmp_path):
    p = tmp_path / "probe.csv"
    mono = [2_000_000_000 + k * T_NS for k in range(300)]
    offset = 1_700_000_000_000_000_000  # system clock
    p.write_text(
        "# loop_probe samples; update_rate_hz=100 dropped=0\nmono_ns,cm_time_ns,period_ns\n"
        + "".join(f"{t},{t + offset},{T_NS}\n" for t in mono),
        encoding="ascii",
    )
    lo, hi = wall_window(read_probe_csv(p), warmup_s=1.0)
    assert lo == pytest.approx((mono[100] + offset) / 1e9)
    assert hi == pytest.approx((mono[-1] + offset) / 1e9)
