from pathlib import Path

from amr_bench.clock_probe import ClockStats, PowerStats


def test_steady_clock_has_no_gaps_or_bursts():
    st = ClockStats()
    for i in range(2000):  # 1 kHz, RTF 1
        st.add(i * 0.001, i * 0.001)
    s = st.summary()
    assert s["n"] == 2000
    assert s["max_gap_ms"] == 1.0
    assert s["gaps_over_ms"] == {"50": 0, "100": 0, "200": 0}
    assert 99.0 <= s["max_sim_ms_per_100ms_wall"] <= 101.0
    assert s["backwards"] == 0


def test_stall_then_burst_is_found():
    st = ClockStats()
    for i in range(1000):  # 1 s at RTF 1
        st.add(i * 0.001, i * 0.001)
    # 300 ms without a message, then 300 ms of sim time within 30 ms of wall.
    for j in range(300):
        st.add(1.3 + j * 0.0001, 1.0 + j * 0.001)
    s = st.summary()
    assert s["max_gap_ms"] == 301.0
    assert s["gaps_over_ms"] == {"50": 1, "100": 1, "200": 1}
    assert s["top_gaps"][0]["wall_s"] == 1.3
    assert s["max_sim_ms_per_100ms_wall"] >= 299.0


def test_backwards_sim_time_is_counted():
    st = ClockStats()
    for wall, sim in ((0.0, 1.0), (0.001, 1.001), (0.002, 0.5), (0.003, 0.501)):
        st.add(wall, sim)
    assert st.summary()["backwards"] == 1


def test_power_stats_count_low_limit_and_low_clock(tmp_path: Path):
    limit = tmp_path / "limit_uw"
    cpus = [tmp_path / f"cpu{i}_freq" for i in range(2)]
    for c in cpus:
        c.write_text("0\n")
    st = PowerStats(str(limit), str(tmp_path / "cpu*_freq"))
    for k, (w, khz) in enumerate(((140, 3_000_000), (10, 400_000), (10, 400_000), (22, 2_000_000))):
        limit.write_text(f"{w * 1_000_000}\n")
        for c in cpus:
            c.write_text(f"{khz}\n")
        st.sample(float(k))
    s = st.summary()
    assert (s["limit_min_w"], s["limit_max_w"]) == (10.0, 140.0)
    assert s["samples_limit_at_or_below_15w"] == 2
    assert (s["mhz_mean_min"], s["samples_mhz_below_500"]) == (400, 2)
    assert s["series"][1] == [1.0, 10.0, 400]


def test_power_stats_without_the_files(tmp_path: Path):
    st = PowerStats(str(tmp_path / "missing"), str(tmp_path / "none*"))
    st.sample(0.0)
    s = st.summary()
    assert s["limit_min_w"] is None and s["mhz_mean_min"] is None
    assert s["series"] == [[0.0, None, None]]
