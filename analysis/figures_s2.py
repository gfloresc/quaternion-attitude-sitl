#!/usr/bin/env python3
"""S2 figures (paper style): for each angle a 2x2 figure (|q_e|, |Omega|, tau components of
the proposed controller vs the Python reference, altitude) with the four controllers.
Reads analysis/out/s2_<controller>_<angle>.npz (from analyze_s2.py).

Usage: python3 analysis/figures_s2.py [--angles 90 120 150]
"""
import argparse, csv, sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import figstyle as fs
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "analysis" / "out"


def reference():
    rows = [r for r in csv.DictReader(open(ROOT / "reference/reference/reference_x500.csv")) if r["run"] == "reg"]
    t = np.array([float(r["t"]) for r in rows])
    qe = np.array([[float(r[f"qe{i}"]) for i in range(4)] for r in rows])
    wt = np.array([[float(r[f"wt{i}"]) for i in (1, 2, 3)] for r in rows])
    tau = np.array([[float(r[f"tau{i}"]) for i in (1, 2, 3)] for r in rows])
    return t, np.linalg.norm(qe[:, 1:], axis=1), np.linalg.norm(wt, axis=1), tau


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--angles", nargs="+", type=int, default=[90, 120, 150])
    ap.add_argument("--controllers", nargs="+", default=["lipschitz", "native", "pd", "ftsmc"])
    ap.add_argument("--out", default=str(ROOT / "analysis" / "figures"))
    ap.add_argument("--tmax", type=float, default=2.0)
    a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    tr, qvr, wnr, taur = reference()
    for ang in a.angles:
        data = {}
        for c in a.controllers:
            f = OUT / f"s2_{c}_{ang}.npz"
            if f.exists():
                data[c] = np.load(f)
        if not data:
            continue
        fig, ax = plt.subplots(2, 2, figsize=(fs.COL2, 3.9))
        for c, d in data.items():
            st = fs.STYLE[c]
            ax[0, 0].plot(d["t"], d["qv"], **st)
            ax[0, 1].plot(d["t"], d["wn"], **st)
            ax[1, 1].plot(d["t"], d["alt"] - d["alt"][0], **st)
        if ang == 90:
            ax[0, 0].plot(tr, qvr, **fs.STYLE["reference"]); ax[0, 1].plot(tr, wnr, **fs.STYLE["reference"])
        d = data.get("lipschitz")
        if d is not None:
            for i, s in enumerate(fs.S_CMP):
                ax[1, 0].plot(d["t_tau"], d["tau"][:, i], lw=1.0, label=rf"$\tau_{i+1}$ SITL", **s)
            if ang == 90:
                for i, s in enumerate(fs.S_CMP):
                    ax[1, 0].plot(tr, taur[:, i], lw=0.7, alpha=0.8, **{**s, "ls": ":"}, label=rf"$\tau_{i+1}$ ref." if i == 0 else None)
        ax[0, 0].set_ylabel(r"$\|q_e\|_2$"); ax[0, 1].set_ylabel(r"$\|\Omega\|_2$ [rad/s]")
        ax[1, 0].set_ylabel(r"$\tau_i$ [N\,m] (proposed)"); ax[1, 1].set_ylabel(r"$\Delta h$ [m]")
        for k, x in enumerate(ax.flat):
            x.set_xlim(0, a.tmax); fs.tag(x, "abcd"[k])
            if k >= 2:
                x.set_xlabel(r"$t$ [s]")
        ax[0, 0].legend(loc="upper right"); ax[1, 0].legend(loc="lower right", ncol=2)
        fig.tight_layout(pad=0.3)
        fig.savefig(out / f"fig_s2_{ang}.pdf"); plt.close(fig)
        print("wrote", out / f"fig_s2_{ang}.pdf")


if __name__ == "__main__":
    main()
