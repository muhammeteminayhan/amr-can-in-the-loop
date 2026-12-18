"""Order statistics shared by the bench analyses.

Percentiles use the nearest-rank method, as amr_controllers::compute_period_stats does,
so a reported p99 is always one of the measured samples.
"""

from __future__ import annotations

import math
from collections.abc import Iterable, Sequence
from dataclasses import asdict, dataclass
from fractions import Fraction


def percentile(sorted_values: Sequence[float], q: float) -> float:
    """Nearest-rank percentile of an ascending sequence, q in [0, 100]."""
    if not sorted_values:
        raise ValueError("no samples")
    if not 0.0 <= q <= 100.0:
        raise ValueError(f"percentile {q} outside [0, 100]")
    return float(sorted_values[nearest_rank(q, len(sorted_values)) - 1])


def nearest_rank(q: float, n: int) -> int:
    """1-based rank ceil(q/100 * n), computed exactly: in floating point 99.9 / 100 * 2000
    is 1998.0000000000002, which would pick the next sample."""
    return max(1, math.ceil(Fraction(str(q)) * n / 100))


@dataclass(frozen=True)
class Summary:
    n: int
    mean: float
    sd: float
    min: float
    p50: float
    p90: float
    p99: float
    p999: float
    max: float

    def as_dict(self) -> dict[str, float]:
        return asdict(self)


def summarize(values: Iterable[float]) -> Summary:
    v = sorted(float(x) for x in values)
    n = len(v)
    if n == 0:
        raise ValueError("no samples")
    mean = math.fsum(v) / n
    sd = math.sqrt(math.fsum((x - mean) ** 2 for x in v) / (n - 1)) if n > 1 else 0.0
    return Summary(
        n=n,
        mean=mean,
        sd=sd,
        min=v[0],
        p50=percentile(v, 50.0),
        p90=percentile(v, 90.0),
        p99=percentile(v, 99.0),
        p999=percentile(v, 99.9),
        max=v[-1],
    )
