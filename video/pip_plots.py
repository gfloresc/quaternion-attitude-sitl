"""PiP plot cards for the video: |q_e| and |tau| (or four |q_e| traces) versus time in the
paper's figure style (matplotlib + LaTeX, black / #0072BD, Times math), rendered once per
shot as a PNG at 2x the card size; the time cursor is drawn per frame by the compositor.

Usage (module): render_pip(signals, kind, t0, t1, out_png)
  signals: {label: (t, y)} ; kind: "qe" | "tau" | "qe4"
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "analysis"))
import figstyle as fs  # noqa: E402  (sets rcParams, pdf backend; we save PNG)
import matplotlib.pyplot as plt  # noqa: E402

CARD_W, CARD_H = 540, 280   # inner size in px (card is 560x300)
DPI = 200


def render_pip(signals: dict, kind: str, t0: float, t1: float, out_png: Path, ylabel: str | None = None, hline: tuple | None = None):
    fig, ax = plt.subplots(figsize=(CARD_W / DPI * 2, CARD_H / DPI * 2), dpi=DPI)
    for label, (t, y) in signals.items():
        st = fs.STYLE.get(label, dict(color=fs.BLACK, ls="-", lw=1.1, label=label))
        m = (t >= t0) & (t <= t1)
        ax.plot(t[m], y[m], **st)
    if hline is not None:   # (level, LaTeX label): e.g. the residual |Delta_0|/k_3 predicted for a constant bias
        ax.axhline(hline[0], color=fs.GRAY, ls="--", lw=0.7, zorder=0)
        ax.annotate(hline[1], xy=(t0 + 0.02 * (t1 - t0), hline[0]), xytext=(0, 2), textcoords="offset points", fontsize=7, color=fs.GRAY, va="bottom")
    ax.set_xlim(t0, t1)
    ax.set_xlabel(r"$t$ [s]")
    ax.set_ylabel(ylabel or {"qe": r"$\|q_e\|_2$", "tau": r"$\|\tau\|_2$ [N\,m]", "qe4": r"$\|q_e\|_2$"}[kind])
    if len(signals) > 1:
        ax.legend(loc="upper right", fontsize=6)
    fig.tight_layout(pad=0.4)
    fig.savefig(out_png, dpi=DPI, transparent=True)
    plt.close(fig)
    return out_png


def cursor_x(t: float, t0: float, t1: float, plot_box: tuple) -> int:
    """x pixel of the time cursor inside the card given the axes box (x0, x1) in px."""
    x0, x1 = plot_box
    return int(x0 + (x1 - x0) * (t - t0) / (t1 - t0))
