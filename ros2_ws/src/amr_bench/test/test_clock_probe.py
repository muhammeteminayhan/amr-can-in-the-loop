from amr_bench.clock_probe import ClockStats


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
