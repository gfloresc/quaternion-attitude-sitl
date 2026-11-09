"""Figure style of the paper (copied from reference/make_all_figures.py).

Deviation: newtxtext/newtxmath are not installed on the SITL machine (no sudo), so the
preamble uses mathptmx (Times text + math).  Set NEWTX=1 in the environment to use the
paper's preamble when the packages are available.
"""
import os
import matplotlib
matplotlib.use("pdf")
import matplotlib as mpl

_PREAMBLE_NEWTX = r"\usepackage{amsmath}\usepackage{newtxtext}\usepackage{newtxmath}"
_PREAMBLE_PTM = r"\usepackage{amsmath}\usepackage{mathptmx}"

mpl.rcParams.update({
    "text.usetex": True, "font.family": "serif",
    "text.latex.preamble": _PREAMBLE_NEWTX if os.environ.get("NEWTX") == "1" else _PREAMBLE_PTM,
    "axes.labelsize": 9, "font.size": 9, "legend.fontsize": 7.5,
    "xtick.labelsize": 8, "ytick.labelsize": 8,
    "lines.linewidth": 1.1,
    "axes.grid": True, "grid.alpha": 0.4, "grid.linestyle": "-", "grid.linewidth": 0.5,
    "grid.color": "#b0b0b0",
    "axes.linewidth": 0.8, "xtick.direction": "in", "ytick.direction": "in",
    "xtick.top": True, "ytick.right": True,
    "xtick.minor.visible": False, "ytick.minor.visible": False,
    "legend.frameon": True, "legend.framealpha": 1.0, "legend.edgecolor": "black",
    "legend.fancybox": False, "legend.handlelength": 2.0, "legend.borderpad": 0.35,
    "legend.labelspacing": 0.25, "legend.columnspacing": 1.0,
    "savefig.dpi": 300, "savefig.bbox": "tight", "savefig.pad_inches": 0.02,
})
COL1, COL2 = 3.5, 7.16
BLACK, BLUE, GRAY = "#000000", "#0072BD", "#7A7A7A"
# four controllers: proposed black solid, native blue dashed, PD gray dash-dot, QFTSMC black dotted
STYLE = {
    "lipschitz": dict(color=BLACK, ls="-", lw=1.2, zorder=4, label="Proposed"),
    "lipschitz_ff1": dict(color=GRAY, ls="-", lw=1.0, zorder=3, label=r"Proposed ($\dot\Omega_d=0$)"),
    "lipschitz_ff0": dict(color=GRAY, ls="--", lw=1.0, zorder=3, label=r"Proposed ($\Omega_d=\dot\Omega_d=0$)"),
    "native": dict(color=BLUE, ls="--", lw=0.9, zorder=3, label="PX4 native"),
    "pd": dict(color=GRAY, ls="-.", lw=1.0, zorder=2, label="PD"),
    "ftsmc": dict(color=BLACK, ls=":", lw=1.0, zorder=1, label="QFTSMC"),
    "ftsmc_bl": dict(color=BLUE, ls=":", lw=1.0, zorder=1, label="QFTSMC (b.l.)"),
    "reference": dict(color=BLUE, ls="--", lw=0.9, zorder=2, label="Reference (Python)"),
}
S_CMP = [dict(color=BLACK, ls="-"), dict(color=BLUE, ls="--"), dict(color=GRAY, ls="-.")]


def tag(ax, s, x=0.02, y=0.95):
    ax.text(x, y, rf"\textbf{{({s})}}", transform=ax.transAxes, va="top", ha="left", fontsize=8)
