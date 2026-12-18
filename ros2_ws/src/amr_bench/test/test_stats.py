import pytest

from amr_bench.stats import percentile, summarize


def test_nearest_rank_percentiles():
    v = list(range(1, 101))  # 1..100
    assert percentile(v, 50) == 50
    assert percentile(v, 99) == 99
    assert percentile(v, 99.9) == 100
    assert percentile(v, 0) == 1
    assert percentile([7.0], 99) == 7.0


def test_percentile_rejects_bad_input():
    with pytest.raises(ValueError):
        percentile([], 50)
    with pytest.raises(ValueError):
        percentile([1.0], 101)


def test_summary():
    s = summarize([3.0, 1.0, 2.0])
    assert (s.n, s.min, s.p50, s.max) == (3, 1.0, 2.0, 3.0)
    assert s.mean == pytest.approx(2.0)
    assert s.sd == pytest.approx(1.0)
    assert summarize([5.0]).sd == 0.0


def test_nearest_rank_is_exact():
    # 99.9 / 100 * 2000 is 1998.0000000000002 in floating point
    values = list(range(1, 2001))
    assert percentile(values, 99.9) == 1998.0
    assert percentile(list(range(1, 1001)), 99.9) == 999.0
