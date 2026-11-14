"""Plots of the video panels: |q_e| and |tau| versus time (one or several controllers),
rendered once per shot as a transparent PNG; the time cursor is drawn per frame by the
compositor from the axes box returned here.

Usage (module): img, box = render_plot(signals, kind, t0, t1, out_png, size=(640, 320))
  signals: {controller: (t, y)} ; kind: "qe" | "tau"
  box: (x0, x1, y0, y1) of the axes in image fractions (origin top-left)
"""
from __future__ import annotations

import sys
from pathlib import Path

import numpy as np
from PIL import Image

sys.path.insert(0, str(Path(__file__).resolve().parents[1] / "analysis"))
import figstyle as fs  # noqa: E402  (sets rcParams, pdf backend; we save PNG)
import matplotlib.pyplot as plt  # noqa: E402

YLABEL = {"qe": r"$\|q_e\|_2$", "tau": r"$\|\tau\|_2$ [N\,m]"}
# several controllers on one axes: the video colours (proposed blue, on top)
MULTI = {"lipschitz": dict(color="#0072BD", lw=1.5, zorder=5), "lipschitz_ff1": dict(color="#0072BD", lw=1.5, zorder=5),
         "ftsmc": dict(color="#D95319", lw=0.9, zorder=2), "pd": dict(color="#141414", lw=1.0, zorder=3),
         "native": dict(color="#7D7D7D", lw=1.0, zorder=1)}


def render_plot(signals: dict, kind: str, t0: float, t1: float, out_png: Path, size=(640, 320), labels: dict | None = None,
                hline: tuple | None = None, ylim: tuple | None = None, legend: bool = True):
    ppi = 130   # panel pixels per figure inch: sets the text size in the panel; rendered at 2x and downsampled
    dpi = 2 * ppi
    fig, ax = plt.subplots(figsize=(size[0] / ppi, size[1] / ppi), dpi=dpi)
    multi = len(signals) > 1
    for c, (t, y) in signals.items():
        m = (t >= t0) & (t <= t1)
        st = dict(MULTI.get(c, dict(color="k", lw=1.1))) if multi else dict(color="k", lw=1.1)
        if multi:
            st["label"] = (labels or {}).get(c, c)
        ax.plot(t[m], y[m], **st)
    if hline is not None:
        ax.axhline(hline[0], color=fs.GRAY, ls="--", lw=0.7, zorder=0)
        ax.annotate(hline[1], xy=(t0 + 0.02 * (t1 - t0), hline[0]), xytext=(0, 2), textcoords="offset points", fontsize=7, color=fs.GRAY, va="bottom")
    ax.set_xlim(t0, t1)
    if ylim:
        ax.set_ylim(*ylim)
    ax.set_xlabel(r"$t$ [s]"); ax.set_ylabel(YLABEL[kind])
    if multi and legend:
        ax.legend(loc="upper right", fontsize=7, ncol=len(signals) if len(signals) <= 2 else 2)
    fig.tight_layout(pad=0.4)
    p = ax.get_position()
    with plt.rc_context({"savefig.bbox": "standard"}):   # keep the figure box: the axes box places the time cursor
        fig.savefig(out_png, dpi=dpi, transparent=True)
    plt.close(fig)
    img = Image.open(out_png).convert("RGBA").resize(size, Image.LANCZOS)
    return img, (p.x0, p.x1, 1 - p.y1, 1 - p.y0)
