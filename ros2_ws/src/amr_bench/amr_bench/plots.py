"""Static figures for the results pages (PNG, light surface).

Colours: categorical slots 1-2 of the reference palette (blue, orange), documented as
passing the colour-vision checks for all pairs; the second encoding is the line style,
so no series is told apart by colour alone. The tables next to each figure carry the
same numbers.
"""

from __future__ import annotations

import textwrap
from collections.abc import Sequence
from dataclasses import dataclass
from pathlib import Path

INK = "#191919"
INK_2 = "#666666"
GRID = "#e7e7e7"
AXIS = "#c2c2c2"
SURFACE = "#ffffff"
BLUE = "#257de0"
ORANGE = "#f47230"


@dataclass
class Series:
    label: str
    values: Sequence[float]
    color: str
    dashed: bool = False


@dataclass
class Panel:
    title: str
    series: list[Series]


def _figure(n: int):
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt

    width = max(7.0, 4.2 * max(1, n))
    fig, axes = plt.subplots(1, max(1, n), figsize=(width, 4.0), squeeze=False, facecolor=SURFACE)
    return plt, fig, axes[0], width


def _style(ax, title: str, xlabel: str) -> None:
    ax.set_facecolor(SURFACE)
    ax.set_title(title, color=INK, fontsize=11, loc="left")
    ax.set_xlabel(xlabel, color=INK_2, fontsize=9)
    ax.grid(True, axis="y", color=GRID, linewidth=0.8)
    ax.set_axisbelow(True)
    for side in ("top", "right", "left"):
        ax.spines[side].set_visible(False)
    ax.spines["bottom"].set_color(AXIS)
    ax.tick_params(colors=INK_2, labelsize=8, length=0)


def _finish(plt, fig, axes, width: float, ylabel: str, title: str, footer: str, path: Path):
    axes[0].set_ylabel(ylabel, color=INK_2, fontsize=9)
    handles, labels = axes[0].get_legend_handles_labels()
    for ax in axes[1:]:
        for h, label in zip(*ax.get_legend_handles_labels(), strict=True):
            if label not in labels:
                handles.append(h)
                labels.append(label)
    fig.suptitle(title, x=0.01, y=0.98, ha="left", color=INK, fontsize=12)
    if handles:
        fig.legend(
            handles,
            labels,
            loc="upper left",
            bbox_to_anchor=(0.005, 0.92),
            ncol=min(4, len(labels)),
            frameon=False,
            fontsize=9,
            labelcolor=INK,
        )
    wrapped = textwrap.fill(footer, width=int(width * 17))
    lines = wrapped.count("\n") + 1
    fig.text(0.01, 0.01, wrapped, color=INK_2, fontsize=7, ha="left", va="bottom")
    fig.tight_layout(rect=(0, 0.035 * lines + 0.01, 1, 0.84))
    path.parent.mkdir(parents=True, exist_ok=True)
    fig.savefig(path, dpi=110, facecolor=SURFACE)
    plt.close(fig)


def _dash(dashed: bool):
    return (0, (4, 2)) if dashed else "solid"


def histogram_panels(
    panels: list[Panel], path: Path, xlabel: str, ylabel: str, title: str, footer: str
) -> None:
    """One step-line histogram panel per entry (shared style, own x range), log y."""
    import numpy as np
    from matplotlib.ticker import FuncFormatter

    plt, fig, axes, width = _figure(len(panels))
    for ax, panel in zip(axes, panels, strict=False):
        values = [np.asarray(s.values, dtype=float) for s in panel.series if len(s.values)]
        if values:
            lo = min(float(v.min()) for v in values)
            hi = max(float(v.max()) for v in values)
            if hi <= lo:
                hi = lo + 1.0
            bins = np.linspace(lo, hi, 121)
            for s, v in zip([s for s in panel.series if len(s.values)], values, strict=True):
                counts, edges = np.histogram(v, bins=bins)
                ax.stairs(
                    np.where(counts > 0, counts, np.nan),
                    edges,
                    color=s.color,
                    linewidth=2.0,
                    linestyle=_dash(s.dashed),
                    label=s.label,
                )
            ax.set_yscale("log")
            ax.set_ylim(bottom=0.6)
            ax.yaxis.set_major_formatter(FuncFormatter(lambda y, _: f"{y:,.0f}" if y >= 1 else ""))
        _style(ax, panel.title, xlabel)
    _finish(plt, fig, axes, width, ylabel, title, footer, path)


@dataclass
class Tail:
    """An exceedance curve: y[i] = fraction of samples >= x[i]; x ascending. ``end`` marks a
    known point past the drawn curve (e.g. the maximum beyond a histogram's range)."""

    label: str
    x: Sequence[float]
    y: Sequence[float]
    color: str
    dashed: bool = False
    end: tuple[float, float] | None = None


@dataclass
class TailPanel:
    title: str
    tails: list[Tail]


def _pct(y: float) -> str:
    if y <= 0:
        return ""
    p = 100.0 * y
    return f"{p:.0f} %" if p >= 1 else f"{p:.{max(0, -int(f'{p:e}'.split('e')[1]))}f} %"


def tail_panels(
    panels: list[TailPanel], path: Path, xlabel: str, ylabel: str, title: str, footer: str
) -> None:
    """Exceedance (1 - CDF) curves, log x and log y: the tail of a latency distribution, where
    p99 reads at 1 % and p99.9 at 0.1 %."""
    from matplotlib.ticker import FuncFormatter, LogLocator

    plt, fig, axes, width = _figure(len(panels))
    for ax, panel in zip(axes, panels, strict=False):
        floor = 1.0
        for t in panel.tails:
            if len(t.x):
                ax.step(
                    t.x,
                    t.y,
                    where="post",
                    color=t.color,
                    linewidth=2.0,
                    linestyle=_dash(t.dashed),
                    label=t.label,
                )
                floor = min(floor, min(t.y))
            if t.end is not None:
                ax.plot(*t.end, marker="o", markersize=8, color=t.color, markeredgecolor=SURFACE)
                floor = min(floor, t.end[1])
        ax.set_xscale("log")
        ax.set_yscale("log")
        ax.set_ylim(bottom=floor / 2, top=1.5)
        ax.xaxis.set_major_formatter(FuncFormatter(lambda x, _: f"{x:,.0f}" if x >= 1 else ""))
        ax.yaxis.set_major_locator(LogLocator(base=10))
        ax.yaxis.set_major_formatter(FuncFormatter(lambda y, _: _pct(y)))
        _style(ax, panel.title, xlabel)
        ax.grid(True, axis="x", which="major", color=GRID, linewidth=0.8)
    _finish(plt, fig, axes, width, ylabel, title, footer, path)
