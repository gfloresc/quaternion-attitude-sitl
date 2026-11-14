#!/usr/bin/env python3
"""S5 figures (paper style): analytic tracking reference.  2x2: |q_e| (log scale), |Omega~|,
torque components of the proposed law, |q_e| of the feedforward variants and the ideal
rigid-body simulation.  Reads analysis/out/s5_<controller>.npz and s5_python.npz.

Usage: python3 analysis/figures_s5.py
"""
import sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import figstyle as fs
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "analysis" / "out"


def load(c):
    f = OUT / f"s5_{c}.npz"
    return np.load(f) if f.exists() else None


def main():
    out = ROOT / "analysis" / "figures"; out.mkdir(parents=True, exist_ok=True)
    data = {c: load(c) for c in ["lipschitz", "native", "pd", "ftsmc", "lipschitz_ff1", "lipschitz_ff0", "python"]}
    data = {c: d for c, d in data.items() if d is not None}
    if "lipschitz" not in data:
        print("no S5 data"); return
    T = data["lipschitz"]["t"][-1]
    fig, ax = plt.subplots(2, 2, figsize=(fs.COL2, 4.3))
    for c in ["ftsmc", "pd", "native", "lipschitz"]:
        if c in data:
            d = data[c]; ax[0, 0].semilogy(d["t"], np.maximum(d["qv"], 1e-4), **fs.STYLE[c]); ax[0, 1].plot(d["t"], d["wn"], **fs.STYLE[c])
    ax[0, 0].set_ylabel(r"$\|q_e\|_2$"); ax[0, 1].set_ylabel(r"$\|\tilde\Omega\|_2$ [rad/s]"); ax[0, 0].set_ylim(1e-3, 1.0)
    ax[0, 0].legend(loc="upper right", ncol=2)
    d = data["lipschitz"]
    for i, (lab, st) in enumerate(zip([r"$\tau_1$", r"$\tau_2$", r"$\tau_3$"], fs.S_CMP)):
        ax[1, 0].plot(d["t_tau"], d["tau"][:, i], label=lab, lw=0.9, **st)
    ax[1, 0].set_ylabel(r"$\tau$ [N\,m] (proposed)"); ax[1, 0].legend(loc="upper right", ncol=3)
    var = [("lipschitz", dict(color=fs.BLACK, ls="-", lw=1.2, label=r"exact $\Omega_d,\dot\Omega_d$")),
           ("lipschitz_ff1", dict(color=fs.BLUE, ls="--", lw=0.9, label=r"$\dot\Omega_d=0$")),
           ("lipschitz_ff0", dict(color=fs.GRAY, ls="-.", lw=1.0, label=r"$\Omega_d=\dot\Omega_d=0$")),
           ("python", dict(color=fs.BLACK, ls=":", lw=1.0, label="ideal rigid body (Python)"))]
    for c, st in var:
        if c in data:
            ax[1, 1].semilogy(data[c]["t"], np.maximum(data[c]["qv"], 1e-4), **st)
    ax[1, 1].set_ylabel(r"$\|q_e\|_2$ (proposed)"); ax[1, 1].set_ylim(1e-4, 1.0); ax[1, 1].legend(loc="center right", ncol=1, fontsize=6.5)
    for k, x in enumerate(ax.flat):
        x.set_xlim(0, T); fs.tag(x, "abcd"[k], y=0.12 if k in (0, 3) else 0.95)
        if k >= 2:
            x.set_xlabel(r"$t$ [s]")
    fig.tight_layout(pad=0.3); fig.savefig(out / "fig_s5_tracking.pdf"); plt.close(fig)
    print("wrote", out / "fig_s5_tracking.pdf")


if __name__ == "__main__":
    main()
