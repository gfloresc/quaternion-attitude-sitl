#!/usr/bin/env python3
"""S3 figures (paper style): per period, 2x2 with |q_e|, |Omega~|, |tau|, position error for
the four controllers, plus an x-y plot of the figure-eight (reference and flown paths).
Reads analysis/out/s3_<controller>_T<period>.npz (from analyze_s3.py).

Usage: python3 analysis/figures_s3.py [--periods 6 4]
"""
import argparse, sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import figstyle as fs
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "analysis" / "out"


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--periods", nargs="+", default=["6", "4", "6_yawhold", "4_yawhold"])
    ap.add_argument("--controllers", nargs="+", default=["lipschitz", "native", "pd", "ftsmc"])
    ap.add_argument("--out", default=str(ROOT / "analysis" / "figures"))
    a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    for per in a.periods:
        data = {c: np.load(OUT / f"s3_{c}_T{per}.npz") for c in a.controllers if (OUT / f"s3_{c}_T{per}.npz").exists()}  # per may carry _yawhold
        if not data:
            continue
        fig, ax = plt.subplots(2, 2, figsize=(fs.COL2, 3.9))
        for c, d in data.items():
            st = fs.STYLE[c]
            ax[0, 0].plot(d["t"], d["qv"], **st)
            ax[0, 1].plot(d["t"], d["wn"], **st)
            ax[1, 0].plot(d["t_tau"], np.linalg.norm(d["tau"], axis=1), **st)
            ax[1, 1].plot(d["t"], d["pos_err"], **st)
        ax[0, 0].set_ylabel(r"$\|q_e\|_2$"); ax[0, 1].set_ylabel(r"$\|\tilde\Omega\|_2$ [rad/s]")
        ax[1, 0].set_ylabel(r"$\|\tau\|_2$ [N\,m]"); ax[1, 1].set_ylabel(r"$\|p-p_{\mathrm{ref}}\|_2$ [m]")
        d0 = next(iter(data.values()))
        for k, x in enumerate(ax.flat):
            x.set_xlim(0, d0["t"][-1]); fs.tag(x, "abcd"[k])
            if k >= 2:
                x.set_xlabel(r"$t$ [s]")
        ax[0, 0].legend(loc="upper right")
        fig.tight_layout(pad=0.3); fig.savefig(out / f"fig_s3_T{per}.pdf"); plt.close(fig)
        # x-y path
        fig, ax = plt.subplots(figsize=(fs.COL1, 2.3))
        ax.plot(d0["Pref"][:, 1], d0["Pref"][:, 0], color=fs.GRAY, ls=":", lw=1.0, label="reference", zorder=0)
        for c, d in data.items():
            st = dict(fs.STYLE[c]); st["lw"] = 0.8
            ax.plot(d["P"][:, 1], d["P"][:, 0], **st)
        ax.set_xlabel(r"$y$ (east) [m]"); ax.set_ylabel(r"$x$ (north) [m]"); ax.set_aspect("equal"); ax.legend(loc="upper right", ncol=2, fontsize=6.5)
        fig.tight_layout(pad=0.3); fig.savefig(out / f"fig_s3_T{per}_xy.pdf"); plt.close(fig)
        print("wrote", out / f"fig_s3_T{per}.pdf", out / f"fig_s3_T{per}_xy.pdf")


if __name__ == "__main__":
    main()
