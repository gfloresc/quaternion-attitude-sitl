#!/usr/bin/env python3
"""S1 figures in the paper style (SPEC Sec. 10): 2x2 like Fig. 2 (|q_e|, |Omega~|, |tau|,
disturbance) for the four controllers, plus a torque-component zoom like Fig. 3 around
the largest pulse train.  Reads analysis/out/s1_<controller>.npz (from analyze_s1.py).

Usage: python3 analysis/figures_s1.py [--out analysis/figures]
"""
import argparse, sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import figstyle as fs
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "analysis" / "out"


def load(ctrl, scenario="s1"):
    f = OUT / f"{scenario}_{ctrl}.npz"
    return np.load(f) if f.exists() else None


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "analysis" / "figures"))
    ap.add_argument("--controllers", nargs="+", default=["lipschitz", "native", "pd", "ftsmc"])
    ap.add_argument("--scenario", default="s1", choices=["s1", "s4"])
    a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    data = {c: load(c, a.scenario) for c in a.controllers}
    data = {c: d for c, d in data.items() if d is not None}

    fig, ax = plt.subplots(2, 2, figsize=(fs.COL2, 3.9))
    for c, d in data.items():
        st = fs.STYLE[c]
        ax[0, 0].plot(d["t"], d["qv"], **st)
        ax[0, 1].plot(d["t"], d["wn"], **st)
        ax[1, 0].plot(d["t_tau"], np.linalg.norm(d["tau"], axis=1), **st)
    d0 = next(iter(data.values()))
    for i, s in enumerate(fs.S_CMP):
        ax[1, 1].plot(d0["t_w"], d0["W"][:, i], lw=0.9, label=rf"$\Delta_{i+1}$", **s)
    ax[0, 0].set_ylabel(r"$\|q_e\|_2$"); ax[0, 1].set_ylabel(r"$\|\tilde\Omega\|_2$ [rad/s]")
    ax[1, 0].set_ylabel(r"$\|\tau\|_2$ [N\,m]"); ax[1, 1].set_ylabel(r"$\Delta_i$ [N\,m]")
    for k, x in enumerate(ax.flat):
        x.set_xlim(0, d0["t"][-1]); fs.tag(x, "abcd"[k])
        if k >= 2:
            x.set_xlabel(r"$t$ [s]")
    ax[0, 0].legend(loc="upper right"); ax[1, 1].legend(loc="upper right", ncol=3)
    fig.tight_layout(pad=0.3)
    fig.savefig(out / f"fig_{a.scenario}_hover.pdf"); plt.close(fig)
    if a.scenario != "s1":
        print("wrote", out / f"fig_{a.scenario}_hover.pdf"); return

    # torque zoom around the pulse train (last group), components, one panel per controller
    t_zoom = (14.8, 16.3)
    fig, ax = plt.subplots(len(data), 1, figsize=(fs.COL1, 1.45 * len(data)), sharex=True)
    ax = np.atleast_1d(ax)
    for k, (c, d) in enumerate(data.items()):
        m = (d["t_tau"] >= t_zoom[0]) & (d["t_tau"] <= t_zoom[1])
        for i, s in enumerate(fs.S_CMP):
            ax[k].plot(d["t_tau"][m], d["tau"][m, i], lw=0.9, label=rf"$\tau_{i+1}$", **s)
        ax[k].set_ylabel(r"$\tau_i$ [N\,m]"); fs.tag(ax[k], "abcd"[k])
        ax[k].text(0.98, 0.93, fs.STYLE[c]["label"], transform=ax[k].transAxes, ha="right", va="top", fontsize=7.5)
    ax[0].legend(loc="lower left", ncol=3); ax[-1].set_xlabel(r"$t$ [s]"); ax[-1].set_xlim(*t_zoom)
    fig.tight_layout(pad=0.3)
    fig.savefig(out / "fig_s1_torque_zoom.pdf"); plt.close(fig)
    print("wrote", out / "fig_s1_hover.pdf", out / "fig_s1_torque_zoom.pdf")


if __name__ == "__main__":
    main()
