"""Master script: runs proposed / QFTSMC / PD, produces the four paper figures
(IEEE two-column, MATLAB-like style) and prints the metrics table in LaTeX.

Figures written to ../figures/:
  fig1_tracking.pdf          proposed controller, tracking, 2x2, double column
  fig2_regulation_cmp.pdf    3-controller regulation comparison, 2x2, double column
  fig3_torque_zoom.pdf       torque components, first 0.5 s, 3x1, single column
  fig4_lyapunov.pdf          V(t) vs bound, regulation + tracking, 2x1, single column
"""
import numpy as np
import matplotlib
matplotlib.use("pdf")
import matplotlib as mpl
import matplotlib.pyplot as plt

from controller_torres import (TorresConfig, desired, rhs_reg, rhs_trk, simulate,
                               qprod, dist, ctrl_reg, ctrl_trk)
from controller_qftsmc_raw import QFTSMCConfig, simulate_qftsmc, postprocess_qftsmc
from controller_pd import PDConfig, simulate_pd, postprocess_pd
from metrics import V_cross, control_metrics, regulation_metrics

# ───────────────────────────── style ──────────────────────────────────────────
mpl.rcParams.update({
    "text.usetex": True, "font.family": "serif",
    "text.latex.preamble": r"\usepackage{amsmath}\usepackage{newtxtext}\usepackage{newtxmath}",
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
# controller styles: proposed black solid, QFTSMC blue dashed, PD gray dash-dot
S_PROP = dict(color=BLACK, ls="-",  lw=1.2, zorder=3, label="Proposed")
S_QFT  = dict(color=BLUE,  ls="--", lw=0.9, zorder=2, label="QFTSMC")
S_PD   = dict(color=GRAY,  ls="-.", lw=1.0, zorder=1, label="PD")
# component styles (tau_1, tau_2, tau_3)
S_CMP = [dict(color=BLACK, ls="-"), dict(color=BLUE, ls="--"), dict(color=GRAY, ls="-.")]

def tag(ax, s, x=0.02, y=0.95):
    ax.text(x, y, rf"\textbf{{({s})}}", transform=ax.transAxes, va="top", ha="left", fontsize=8)

def vnorm(X): return np.linalg.norm(np.asarray(X), axis=1)

# ───────────────────────────── configuration ──────────────────────────────────
cfg = TorresConfig()
cfg.dt, cfg.stride = 1e-4, 1
cfg.k1 = 5.0
cfg.k4 = 13.0
cfg.eta1 = cfg.eta2 = 3.0
qcfg, pcfg = QFTSMCConfig(), PDConfig()

print(f"k1={cfg.k1} k3={cfg.k3} k4={cfg.k4} kap={cfg.kap} b={cfg.b}  eta=({cfg.eta1},{cfg.eta2},{cfg.eta3},{cfg.eta4})")
print(f"beta_q={cfg.beta_q:.4f} beta_w={cfg.beta_w:.4f} c2={cfg.c2:.3f} lambda={cfg.lam_exp:.5f}")
assert cfg.beta_q > 0 and cfg.beta_w > 0

def ic_reg(deg=170.0):
    a = np.radians(deg); ax = np.array([1., 1., 1.])/np.sqrt(3)
    return np.array([np.cos(a/2), *(np.sin(a/2)*ax)]), np.array([0.5, -0.7, 0.3])
def ic_trk(deg=140.0):
    Qd0, _, _ = desired(0.0, cfg)
    a = np.radians(deg); ax = np.array([1., 1., 1.])/np.sqrt(3)
    dQ = np.array([np.cos(a/2), *(np.sin(a/2)*ax)])
    Q0 = qprod(Qd0, dQ); Q0 /= np.linalg.norm(Q0)
    return Q0, np.array([0.4, -0.5, 0.3])
Q0, O0 = ic_reg(); Q0t, O0t = ic_trk()
print(f"Q(0) reg = {np.round(Q0,3)}, Omega(0) = {O0}")

# ───────────────────────────── simulations ────────────────────────────────────
print("proposed regulation ..."); t_r, Qh_r, Oh_r = simulate(rhs_reg, Q0, O0, cfg, True)
print("proposed tracking   ..."); t_t, Qh_t, Oh_t = simulate(rhs_trk, Q0t, O0t, cfg, True)
print("QFTSMC regulation   ..."); t_q, Qh_q, Oh_q = simulate_qftsmc(Q0, O0, cfg, qcfg, True)
print("PD regulation       ..."); t_p, Qh_p, Oh_p = simulate_pd(Q0, O0, cfg, pcfg, True)

tau_r = np.array([ctrl_reg(Qh_r[k], Oh_r[k], t_r[k], cfg) for k in range(len(t_r))])
V_r   = np.array([V_cross(Qh_r[k,0], Qh_r[k,1:], Oh_r[k], cfg) for k in range(len(t_r))])
d_r   = np.array([dist(Oh_r[k], Qh_r[k,1:], t_r[k], cfg) for k in range(len(t_r))])
Qe_t = np.zeros_like(Qh_t); Ot_t = np.zeros_like(Oh_t); tau_t = np.zeros_like(Oh_t)
for k in range(len(t_t)):
    tau_t[k], Qe_t[k], Ot_t[k] = ctrl_trk(Qh_t[k], Oh_t[k], t_t[k], cfg)
V_t = np.array([V_cross(Qe_t[k,0], Qe_t[k,1:], Ot_t[k], cfg) for k in range(len(t_t))])
d_t = np.array([dist(Ot_t[k], Qe_t[k,1:], t_t[k], cfg) for k in range(len(t_t))])
tau_q, Sq_q, dn_q = postprocess_qftsmc(t_q, Qh_q, Oh_q, cfg, qcfg)
tau_p, dn_p       = postprocess_pd(t_p, Qh_p, Oh_p, cfg, pcfg)

print(f"reg: min q0={Qh_r[:,0].min():.4f}  |qv(T)|={np.linalg.norm(Qh_r[-1,1:]):.4f}  peak tau={np.abs(tau_r).max():.1f}")
print(f"trk: min q0e={Qe_t[:,0].min():.4f} |qve(T)|={np.linalg.norm(Qe_t[-1,1:]):.4f} peak tau={np.abs(tau_t).max():.1f}")
print(f"bound reg max V/Vb = {np.max(V_r/(V_r[0]*np.exp(-cfg.lam_exp*t_r))):.4f}; trk = {np.max(V_t/(V_t[0]*np.exp(-cfg.lam_exp*t_t))):.4f}")

# ───────────────────────────── metrics ────────────────────────────────────────
p = {"Proposed": regulation_metrics(t_r, Qh_r, Oh_r, tau_r, qv_tol=0.05),
     "QFTSMC":   regulation_metrics(t_q, Qh_q, Oh_q, tau_q, qv_tol=0.05),
     "PD":       regulation_metrics(t_p, Qh_p, Oh_p, tau_p, qv_tol=0.05)}
m = {"Proposed": control_metrics(t_r, tau_r), "QFTSMC": control_metrics(t_q, tau_q), "PD": control_metrics(t_p, tau_p)}

def fmt(x):
    if np.isnan(x): return "--"
    if abs(x) >= 1e4:
        e = int(np.floor(np.log10(abs(x)))); return rf"${x/10**e:.2f}\times10^{{{e}}}$"
    return f"{x:.3f}"
rows = [
    (r"$\|q_v\|_{L_1}$", "L1_qv", p, True), (r"$\|q_v\|_{L_2}^2$", "L2_qv", p, True),
    (r"$\mathrm{ITAE}(q_v)$", "ITAE_qv", p, True), (r"$t_s(q_v)$ [s]", "ts_qv", p, True),
    (r"$\|\Omega\|_{\max}$ [rad/s]", "peak_O", p, True), (r"$\|\Omega\|_{L_2}^2$", "L2_O", p, True),
    (r"$\|q_v(T)\|$", "qv_final", p, True), (r"$\|\Omega(T)\|$ [rad/s]", "O_final", p, True),
    (r"$\|\tau\|_{\max}$ [N\,m]", "peak_tau", m, True), (r"$\|\tau\|_{L_1}$", "L1_tau", m, True),
    (r"$\|\tau\|_{L_2}^2$", "L2_tau", m, True), (r"$\mathrm{TV}(\tau)$", "TV_tau", m, True),
    (r"$\|\dot\tau\|_{\max}$", "peak_dtau", m, True),
]
print("\n% ---- LaTeX table rows ----")
for lab, key, src, lower_better in rows:
    vals = [src[c][key] for c in ("Proposed", "QFTSMC", "PD")]
    finite = [v for v in vals if not np.isnan(v)]
    best = min(finite) if lower_better else max(finite)
    cells = [(r"\textbf{" + fmt(v) + "}") if (not np.isnan(v) and v == best) else fmt(v) for v in vals]
    print(f"{lab} & " + " & ".join(cells) + r" \\")

np.savez("all_runs.npz", t_r=t_r, Qh_r=Qh_r, Oh_r=Oh_r, tau_r=tau_r, V_r=V_r, d_r=d_r,
         t_t=t_t, Qe_t=Qe_t, Ot_t=Ot_t, tau_t=tau_t, V_t=V_t, d_t=d_t,
         t_q=t_q, Qh_q=Qh_q, Oh_q=Oh_q, tau_q=tau_q, t_p=t_p, Qh_p=Qh_p, Oh_p=Oh_p, tau_p=tau_p,
         lam=cfg.lam_exp)

# ───────────────────────────── Fig 1: tracking (proposed) ─────────────────────
fig, A = plt.subplots(2, 2, figsize=(COL2, 3.6))
ax = A[0,0]; ax.plot(t_t, vnorm(Qe_t[:,1:]), color=BLACK); ax.set_ylabel(r"$\|q_e\|_2$"); tag(ax, "a")
ax = A[0,1]; ax.plot(t_t, vnorm(Ot_t), color=BLACK); ax.set_ylabel(r"$\|\tilde\Omega\|_2$ [rad/s]"); tag(ax, "b")
ax = A[1,0]
for i, st in enumerate(S_CMP): ax.plot(t_t, tau_t[:,i], label=rf"$\tau_{i+1}$", **st)
ax.set_ylabel(r"$\tau$ [N$\cdot$m]"); ax.set_xlabel("Time [s]"); tag(ax, "c")
ax.set_ylim(np.min(tau_t)*1.35, max(np.max(tau_t)*1.12, 0.35*abs(np.min(tau_t)))); ax.legend(loc="lower right", ncol=3)
ax = A[1,1]
for i, st in enumerate(S_CMP): ax.plot(t_t, d_t[:,i], label=rf"$\Delta_{i+1}$", **st)
ax.set_ylabel(r"$\Delta$ [N$\cdot$m]"); ax.set_xlabel("Time [s]"); tag(ax, "d")
ax.set_ylim(np.min(d_t)*1.75, np.max(d_t)*1.15); ax.legend(loc="lower right", ncol=3)
for ax in A.flat: ax.set_xlim(0, cfg.T)
fig.align_ylabels(A[:,0]); fig.align_ylabels(A[:,1]); fig.tight_layout(pad=0.3, h_pad=0.6, w_pad=0.8)
fig.savefig("../figures/fig1_tracking.pdf"); print("saved fig1_tracking.pdf")

# ───────────────────────────── Fig 2: regulation comparison ───────────────────
fig, A = plt.subplots(2, 2, figsize=(COL2, 3.6))
runs = [(t_r, Qh_r, Oh_r, tau_r, S_PROP), (t_q, Qh_q, Oh_q, tau_q, S_QFT), (t_p, Qh_p, Oh_p, tau_p, S_PD)]
for t, Q, O, tau, st in runs:
    A[0,0].plot(t, vnorm(Q[:,1:]), **st)
    A[0,1].plot(t, vnorm(O), **{k:v for k,v in st.items() if k!="label"})
    A[1,0].plot(t, vnorm(tau), **{k:v for k,v in st.items() if k!="label"})
A[0,0].set_ylabel(r"$\|q_v\|_2$"); tag(A[0,0], "a"); A[0,0].legend(loc="upper right", ncol=1)
A[0,1].set_ylabel(r"$\|\Omega\|_2$ [rad/s]"); tag(A[0,1], "b")
A[1,0].set_ylabel(r"$\|\tau\|_2$ [N$\cdot$m]"); A[1,0].set_xlabel("Time [s]"); tag(A[1,0], "c")
A[1,0].set_ylim(0, 40)   # peaks are reported in the table; keep the chattering floor visible
ax = A[1,1]
for i, st in enumerate(S_CMP): ax.plot(t_r, d_r[:,i], label=rf"$\Delta_{i+1}$", **st)
ax.set_ylabel(r"$\Delta$ [N$\cdot$m]"); ax.set_xlabel("Time [s]"); tag(ax, "d")
ax.set_ylim(np.min(d_r)*1.75, np.max(d_r)*1.15); ax.legend(loc="lower right", ncol=3)
for ax in A.flat: ax.set_xlim(0, cfg.T)
fig.align_ylabels(A[:,0]); fig.align_ylabels(A[:,1]); fig.tight_layout(pad=0.3, h_pad=0.6, w_pad=0.8)
fig.savefig("../figures/fig2_regulation_cmp.pdf"); print("saved fig2_regulation_cmp.pdf")

# ───────────────────────────── Fig 3: torque zoom (steady-state window) ──────
t0, t1 = 2.000, 2.020
fig, A = plt.subplots(3, 1, figsize=(COL1, 3.9), sharex=True)
for i in range(3):
    ax = A[i]
    ax.plot(t_q, tau_q[:,i], color=BLUE, ls="--", lw=0.6, alpha=0.8, zorder=1, label="QFTSMC" if i==0 else None)
    ax.plot(t_p, tau_p[:,i], color=GRAY, ls="-.", lw=1.0, zorder=2, label="PD" if i==0 else None)
    ax.plot(t_r, tau_r[:,i], color=BLACK, ls="-", lw=1.2, zorder=3, label="Proposed" if i==0 else None)
    ax.set_ylabel(rf"$\tau_{i+1}$ [N$\cdot$m]"); tag(ax, "abc"[i]); ax.set_xlim(t0, t1)
    mq = (t_q>=t0)&(t_q<=t1)
    lo = min(tau_r[(t_r>=t0)&(t_r<=t1),i].min(), tau_p[(t_p>=t0)&(t_p<=t1),i].min(), tau_q[mq,i].min())
    hi = max(tau_r[(t_r>=t0)&(t_r<=t1),i].max(), tau_p[(t_p>=t0)&(t_p<=t1),i].max(), tau_q[mq,i].max())
    pad = 0.25*(hi-lo); ax.set_ylim(lo-pad, hi+pad+(0.55*(hi-lo) if i==0 else 0))
A[0].legend(loc="upper right", ncol=3); A[-1].set_xlabel("Time [s]")
A[-1].xaxis.set_major_formatter(mpl.ticker.FormatStrFormatter("%.3f"))
fig.align_ylabels(A); fig.tight_layout(pad=0.3, h_pad=0.4)
fig.savefig("../figures/fig3_torque_zoom.pdf"); print("saved fig3_torque_zoom.pdf")

# ───────────────────────────── Fig 4: Lyapunov ────────────────────────────────
fig, A = plt.subplots(2, 1, figsize=(COL1, 3.4), sharex=True)
for ax, t, V in [(A[0], t_r, V_r), (A[1], t_t, V_t)]:
    ax.semilogy(t, np.maximum(V, 1e-6), color=BLACK, label=r"$V(t)$")
    ax.semilogy(t, V[0]*np.exp(-cfg.lam_exp*t), color=BLUE, ls="--",
                label=rf"$V(0)e^{{-\lambda t}}$, $\lambda={cfg.lam_exp:.3f}$")
    ax.set_ylabel(r"$V$"); ax.set_ylim(1e-4, 5e3); ax.set_xlim(0, cfg.T)
    ax.legend(loc="center right", bbox_to_anchor=(0.985, 0.62)); ax.yaxis.set_minor_locator(mpl.ticker.NullLocator())
tag(A[0], "a"); tag(A[1], "b"); A[1].set_xlabel("Time [s]")
fig.align_ylabels(A); fig.tight_layout(pad=0.3, h_pad=0.5)
fig.savefig("../figures/fig4_lyapunov.pdf"); print("saved fig4_lyapunov.pdf")
