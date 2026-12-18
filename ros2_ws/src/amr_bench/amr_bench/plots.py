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


def histogram_panels(
    panels: list[Panel], path: Path, xlabel: str, ylabel: str, title: str, footer: str
) -> None:
    """One step-line histogram panel per entry (shared style, own x range), log y."""
    import matplotlib

    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    import numpy as np
    from matplotlib.ticker import FuncFormatter

    n = max(1, len(panels))
    width = max(7.0, 4.2 * n)
    fig, axes = plt.subplots(1, n, figsize=(width, 4.0), squeeze=False, facecolor=SURFACE)
    for ax, panel in zip(axes[0], panels, strict=False):
        ax.set_facecolor(SURFACE)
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
                    linestyle=(0, (4, 2)) if s.dashed else "solid",
                    label=s.label,
                )
            ax.set_yscale("log")
            ax.set_ylim(bottom=0.6)
            ax.yaxis.set_major_formatter(FuncFormatter(lambda y, _: f"{y:,.0f}" if y >= 1 else ""))
        ax.set_title(panel.title, color=INK, fontsize=11, loc="left")
        ax.set_xlabel(xlabel, color=INK_2, fontsize=9)
        ax.grid(True, axis="y", color=GRID, linewidth=0.8)
        ax.set_axisbelow(True)
        for side in ("top", "right", "left"):
            ax.spines[side].set_visible(False)
        ax.spines["bottom"].set_color(AXIS)
        ax.tick_params(colors=INK_2, labelsize=8, length=0)
    axes[0][0].set_ylabel(ylabel, color=INK_2, fontsize=9)
    handles, labels = axes[0][0].get_legend_handles_labels()
    for ax in axes[0][1:]:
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
