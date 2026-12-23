#!/usr/bin/env python3
"""Final SITL figures of the paper (Section VI), from the arrays in analysis/out (no ULogs needed).

  fig5_sitl_tracking.pdf     S5, 7.16 x 3.9 in, 2x2
  fig6_sitl_recovery.pdf     S2 at 90 deg, 7.16 x 3.6 in, 2x2
  fig7_sitl_torque_zoom.pdf  S1, 3.5 x 3.4 in, 4 stacked panels

and, with --compact, shorter alternatives for a page-limited version:

  fig5_sitl_tracking_compact.pdf     7.16 x 2.0 in, 1x2 (panels (a) and (d) of the full figure)
  fig6_sitl_recovery_compact.pdf     3.5 x 2.6 in, 2 stacked (|q_e| and |Omega|)
  fig7_sitl_torque_zoom_compact.pdf  3.5 x 1.9 in, 2 stacked (proposed and QFTSMC)

Next to each PDF a CSV with the plotted curves (columns: panel, curve, t, y).
Fonts: newtxtext + newtxmath (NEWTX=1 is set here; see figstyle.py).

Usage: python3 analysis/figures_paper.py [--out analysis/figures_paper] [--compact]
"""
import argparse, csv, json, os, sys
from pathlib import Path

import numpy as np

os.environ.setdefault("NEWTX", "1")
sys.path.insert(0, str(Path(__file__).resolve().parent))
import figstyle as fs
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "analysis" / "out"
plt.rcParams.update({"savefig.pad_inches": 0.01, "legend.fontsize": 7, "lines.linewidth": 0.9})

# the same line for the same controller in every figure
CTRL = {
    "lipschitz": dict(color=fs.BLACK, ls="-", lw=1.0, zorder=4, label="Proposed"),
    "native": dict(color=fs.BLUE, ls="--", lw=0.8, zorder=3, label="PX4 native"),
    "pd": dict(color=fs.GRAY, ls="-.", lw=0.9, zorder=2, label="PD"),
    "ftsmc": dict(color=fs.BLACK, ls=":", lw=0.9, zorder=1, label="QFTSMC"),
}
IDEAL = dict(color=fs.GRAY, ls="-", lw=0.7, zorder=0, label="Ideal rigid body")
COMP = [dict(color=fs.BLACK, ls="-", lw=0.9), dict(color=fs.BLUE, ls="--", lw=0.8), dict(color=fs.GRAY, ls="-.", lw=0.9)]
TIME = "Time [s]"


class Rec:
    """Plots a curve and keeps it for the CSV."""

    def __init__(self):
        self.rows = []

    def plot(self, ax, panel, curve, t, y, log=False, **st):
        (ax.semilogy if log else ax.plot)(t, y, **st)
        self.rows += [(panel, curve, f"{a:.5f}", f"{b:.6g}") for a, b in zip(t, y)]

    def save(self, path):
        with open(path, "w", newline="") as f:
            w = csv.writer(f); w.writerow(["panel", "curve", "t", "y"]); w.writerows(self.rows)


def tag(ax, s, loc="ul", extra=""):
    x, ha = (0.015, "left") if loc[1] == "l" else (0.985, "right")
    y, va = (0.965, "top") if loc[0] == "u" else (0.04, "bottom")
    ax.text(x, y, rf"\textbf{{({s})}}" + (f" {extra}" if extra else ""), transform=ax.transAxes, va=va, ha=ha, fontsize=8)


def headroom(ax, top=0.0, bottom=0.0):
    """Extend the y limits by fractions of the data span (room for tags and legends)."""
    lo, hi = ax.get_ylim()
    ax.set_ylim(lo - bottom * (hi - lo), hi + top * (hi - lo))


def finish(fig, rec, out, name, w, h, **adj):
    fig.set_size_inches(w, h)
    fig.subplots_adjust(**adj)
    fig.savefig(out / f"{name}.pdf"); plt.close(fig)
    rec.save(out / f"{name}.csv")
    print("wrote", out / f"{name}.pdf")


def load(name):
    f = OUT / f"{name}.npz"
    return np.load(f) if f.exists() else None


def win(t, y, t0, t1):
    m = (t >= t0) & (t <= t1)
    return t[m], y[m]


# ───────────────────────────── Fig. 5: S5 tracking ─────────────────────────────
FF = [("lipschitz", dict(color=fs.BLACK, ls="-", lw=1.0, zorder=4, label=r"Exact $\Omega_d,\dot\Omega_d$")),
      ("lipschitz_ff1", dict(color=fs.BLUE, ls="--", lw=0.8, zorder=3, label=r"$\dot\Omega_d=0$")),
      ("lipschitz_ff0", dict(color=fs.GRAY, ls="-.", lw=0.9, zorder=2, label=r"$\Omega_d=\dot\Omega_d=0$")),
      ("python", IDEAL)]


def s5_error(ax, rec, panel, data):
    for c in ["lipschitz", "native", "pd", "ftsmc"]:
        d = data[c]; rec.plot(ax, panel, c, d["t"], np.maximum(d["qv"], 1e-4), log=True, **CTRL[c])
    ax.set_ylabel(r"$\|q_e\|_2$"); ax.set_ylim(1e-3, 6.0)
    ax.set_yticks([1e-3, 1e-2, 1e-1, 1e0])
    ax.legend(loc="upper right", ncol=4, columnspacing=0.8, handlelength=1.8)


def s5_ff(ax, rec, panel, data):
    for c, st in FF:
        d = data[c]; rec.plot(ax, panel, c, d["t"], np.maximum(d["qv"], 1e-5), log=True, **st)
    ax.set_ylabel(r"$\|q_e\|_2$"); ax.set_ylim(1e-4, 30.0)
    ax.set_yticks([1e-4, 1e-3, 1e-2, 1e-1, 1e0])
    ax.legend(loc="upper right", ncol=2, columnspacing=0.8, handlelength=1.8)


def fig5(out, compact):
    data = {c: load(f"s5_{c}") for c in ["lipschitz", "native", "pd", "ftsmc", "lipschitz_ff1", "lipschitz_ff0", "python"]}
    T = data["lipschitz"]["t"][-1]; rec = Rec()
    if compact:
        fig, ax = plt.subplots(1, 2)
        s5_error(ax[0], rec, "a", data); s5_ff(ax[1], rec, "b", data)
        for k, x in enumerate(ax):
            x.set_xlim(0, T); x.set_xlabel(TIME, labelpad=1); tag(x, "ab"[k], "ul")
        return finish(fig, rec, out, "fig5_sitl_tracking_compact", fs.COL2, 2.0, left=0.062, right=0.995, bottom=0.165, top=0.985, wspace=0.2)
    fig, ax = plt.subplots(2, 2, sharex=True)
    s5_error(ax[0, 0], rec, "a", data)
    for c in ["lipschitz", "native", "pd", "ftsmc"]:
        d = data[c]; rec.plot(ax[0, 1], "b", c, d["t"], d["wn"], **CTRL[c])
    ax[0, 1].set_ylabel(r"$\|\tilde\Omega\|_2$ [rad/s]"); ax[0, 1].set_ylim(-0.15, 4.4)
    d = data["lipschitz"]
    for i, st in enumerate(COMP):
        rec.plot(ax[1, 0], "c", f"tau{i+1}", d["t_tau"], d["tau"][:, i], label=rf"$\tau_{i+1}$", **st)
    ax[1, 0].set_ylabel(r"$\tau_i$ [N\,m]"); ax[1, 0].set_ylim(-0.3, 0.62)
    ax[1, 0].legend(loc="upper right", ncol=3, columnspacing=0.8, handlelength=1.8)
    s5_ff(ax[1, 1], rec, "d", data)
    for k, x in enumerate(ax.flat):
        x.set_xlim(0, T); tag(x, "abcd"[k], "ur" if k == 1 else "ul")
        if k >= 2:
            x.set_xlabel(TIME, labelpad=1)
    finish(fig, rec, out, "fig5_sitl_tracking", fs.COL2, 3.9, left=0.062, right=0.995, bottom=0.085, top=0.992, wspace=0.2, hspace=0.07)


# ───────────────────────────── Fig. 6: S2 recovery from 90 deg ─────────────────────────────
def ideal_regulation():
    rows = [r for r in csv.DictReader(open(ROOT / "reference/reference/reference_x500.csv")) if r["run"] == "reg"]
    t = np.array([float(r["t"]) for r in rows])
    qe = np.array([[float(r[f"qe{i}"]) for i in range(4)] for r in rows])
    wt = np.array([[float(r[f"wt{i}"]) for i in (1, 2, 3)] for r in rows])
    tau = np.array([[float(r[f"tau{i}"]) for i in (1, 2, 3)] for r in rows])
    return t, np.linalg.norm(qe[:, 1:], axis=1), np.linalg.norm(wt, axis=1), tau


def fig6(out, compact, tmax=1.5):   # the SITL windows are 1.5 s long
    # the flight with the median settling time among the five of Table IV
    rep = json.load(open(OUT / "s2_rep_metrics.json"))["90"]
    data = {c: load(f"s2_rep_{c}_90_r{rep[c]['median_flight']}") for c in ["lipschitz", "native", "pd", "ftsmc"]}
    tr, qr, wr, taur = ideal_regulation(); m = tr <= tmax; rec = Rec()
    fig, ax = plt.subplots(2, 1, sharex=True) if compact else plt.subplots(2, 2, sharex=True)
    a = ax.flat
    for c, d in data.items():
        rec.plot(a[0], "a", c, d["t"], d["qv"], **CTRL[c]); rec.plot(a[1], "b", c, d["t"], d["wn"], **CTRL[c])
    rec.plot(a[0], "a", "ideal", tr[m], qr[m], **IDEAL); rec.plot(a[1], "b", "ideal", tr[m], wr[m], **IDEAL)
    a[0].set_ylabel(r"$\|q_e\|_2$"); a[1].set_ylabel(r"$\|\Omega\|_2$ [rad/s]")
    a[0].legend(loc="upper right", handlelength=1.8)
    if compact:
        for k, x in enumerate(a):
            x.set_xlim(0, tmax); x.set_xticks(np.arange(0, tmax + 1e-9, 0.5)); tag(x, "ab"[k], "ll" if k == 0 else "ur")
        a[1].set_xlabel(TIME, labelpad=1)
        return finish(fig, rec, out, "fig6_sitl_recovery_compact", fs.COL1, 2.6, left=0.125, right=0.975, bottom=0.125, top=0.99, hspace=0.07)
    d = data["lipschitz"]
    for i, st in enumerate(COMP):
        rec.plot(a[2], "c", f"tau{i+1}", d["t_tau"], d["tau"][:, i], label=rf"$\tau_{i+1}$", **st)
    rec.plot(a[2], "c", "tau1_ideal", tr[m], taur[m, 0], color=fs.BLACK, ls=":", lw=0.9, label=r"$\tau_1$ ideal")
    a[2].set_ylabel(r"$\tau_i$ [N\,m]"); a[2].legend(loc="lower right", ncol=2, columnspacing=0.8, handlelength=1.8)
    for c, d in data.items():
        rec.plot(a[3], "d", c, d["t"], d["alt"] - d["alt"][0], **CTRL[c])
    a[3].set_ylabel(r"$\Delta h$ [m]")
    for k, x in enumerate(a):
        x.set_xlim(0, tmax); tag(x, "abcd"[k], ["ll", "ur", "ur", "ll"][k])
        if k >= 2:
            x.set_xlabel(TIME, labelpad=1)
    finish(fig, rec, out, "fig6_sitl_recovery", fs.COL2, 3.6, left=0.078, right=0.985, bottom=0.092, top=0.992, wspace=0.17, hspace=0.07)


# ───────────────────────────── Fig. 7: S1 torque zoom ─────────────────────────────
def fig7(out, compact, t0=14.8, t1=16.3):
    ctrls = ["lipschitz", "ftsmc"] if compact else ["lipschitz", "native", "pd", "ftsmc"]
    rec = Rec()
    fig, ax = plt.subplots(len(ctrls), 1, sharex=True)
    for k, c in enumerate(ctrls):
        d = load(f"s1_{c}")
        for i, st in enumerate(COMP):
            t, y = win(d["t_tau"], d["tau"][:, i], t0, t1)
            rec.plot(ax[k], "abcd"[k], f"{c}_tau{i+1}", t, y, label=rf"$\tau_{i+1}$", **st)
        ax[k].set_ylabel(r"$\tau_i$ [N\,m]", labelpad=2); ax[k].set_xlim(t0, t1)
        ax[k].margins(y=0.06); headroom(ax[k], top=0.38)
        tag(ax[k], "abcd"[k], "ul", extra=CTRL[c]["label"])
    ax[0].legend(loc="upper right", ncol=3, columnspacing=0.8, handlelength=1.8, borderpad=0.25)
    ax[-1].set_xlabel(TIME, labelpad=1)
    fig.align_ylabels(ax)
    name, h = ("fig7_sitl_torque_zoom_compact", 1.9) if compact else ("fig7_sitl_torque_zoom", 3.4)
    finish(fig, rec, out, name, fs.COL1, h, left=0.15, right=0.99, bottom=0.17 if compact else 0.095, top=0.99, hspace=0.07)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--out", default=str(ROOT / "analysis" / "figures_paper"))
    ap.add_argument("--compact", action="store_true", help="also write the shorter alternatives")
    a = ap.parse_args()
    out = Path(a.out); out.mkdir(parents=True, exist_ok=True)
    plt.rcParams["savefig.bbox"] = "standard"   # exact figure sizes
    for f in (fig5, fig6, fig7):
        f(out, False)
        if a.compact:
            f(out, True)


if __name__ == "__main__":
    main()
