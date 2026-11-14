"""Metric definitions shared by the scenario analyses.

Copied from reference/metrics.py (the paper's Table III definitions) so that the
numbers are comparable with the paper, plus the position / altitude metrics of
SPEC Sec. 9.  All signals are on a common time base t [s] with samples at the
controller/log rate (~240 Hz in SITL; stated in the tables).
"""
from __future__ import annotations

import numpy as np


def settling_time(t, y, tol):
    """First time after which y stays below tol (nan if never)."""
    t = np.asarray(t); y = np.asarray(y)
    below = y <= tol
    if not below.any():
        return float("nan")
    # last index where y > tol
    above = np.where(~below)[0]
    if len(above) == 0:
        return float(t[0])
    k = above[-1] + 1
    return float(t[k]) if k < len(t) else float("nan")


def attitude_metrics(t, qv, wn, t_ref=None, qv_tol=None):
    """|qv|_{L1}, |qv|_{L2}^2, ITAE, t_s(5 %), |Omega|_max, |Omega|_{L2}^2, |qv(T)|.
    t_s uses 5 % of the initial |qv| unless qv_tol is given."""
    t = np.asarray(t) - (t[0] if t_ref is None else t_ref)
    tol = 0.05 * qv[0] if qv_tol is None else qv_tol
    return {
        "qv_L1": float(np.trapezoid(qv, t)),
        "qv_L2sq": float(np.trapezoid(qv ** 2, t)),
        "ITAE": float(np.trapezoid(t * qv, t)),
        "ts_5pct": settling_time(t, qv, tol),
        "qv_peak": float(qv.max()),
        "w_max": float(wn.max()),
        "w_L2sq": float(np.trapezoid(wn ** 2, t)),
        "qv_final": float(qv[-1]),
    }


def torque_metrics(t, tau):
    """|tau|_max (component), |tau|_{L1}, |tau|_{L2}^2, TV(tau), |tau_dot|_max."""
    t = np.asarray(t); tau = np.asarray(tau, dtype=float)
    # the raw QFTSMC law is singular at q_e,i = 0 (|q_e|^(p-1)); the module publishes 0 for a
    # non-finite normalized torque, so count those samples and treat them as 0 here
    bad = ~np.isfinite(tau).all(axis=1)
    tau = np.where(np.isfinite(tau), tau, 0.0)
    tn = np.linalg.norm(tau, axis=1)
    dt = np.diff(t); dt = np.where(dt > 0, dt, np.nan)
    dtau = np.diff(tau, axis=0)
    tau_dot = np.linalg.norm(dtau, axis=1) / dt
    return {
        "nonfinite_samples": int(bad.sum()),
        "tau_max": float(np.abs(tau).max()),
        "tau_L1": float(np.trapezoid(tn, t)),
        "tau_L2sq": float(np.trapezoid(tn ** 2, t)),
        "TV_tau": float(np.nansum(np.linalg.norm(dtau, axis=1))),
        "taudot_max": float(np.nanmax(tau_dot)) if len(tau_dot) else 0.0,
    }


def position_metrics(t, p, p_ref):
    e = np.linalg.norm(p - p_ref, axis=1)
    return {"pos_rmse": float(np.sqrt(np.mean(e ** 2))), "pos_max": float(e.max())}


# ─────────────────────────── table rendering ───────────────────────────
METRIC_LABELS = {
    "qv_L1": (r"$\|q_v\|_{L_1}$", "{:.4f}", "min"),
    "qv_L2sq": (r"$\|q_v\|_{L_2}^2$", "{:.5f}", "min"),
    "ITAE": (r"ITAE", "{:.4f}", "min"),
    "ts_5pct": (r"$t_s$ (5\,\%) [s]", "{:.2f}", "min"),
    "qv_peak": (r"$\|q_v\|_{\max}$", "{:.4f}", "min"),
    "w_max": (r"$\|\Omega\|_{\max}$ [rad/s]", "{:.3f}", "min"),
    "w_L2sq": (r"$\|\Omega\|_{L_2}^2$", "{:.4f}", "min"),
    "qv_final": (r"$\|q_v(T)\|$", "{:.4f}", "min"),
    "tau_max": (r"$\|\tau\|_{\max}$ [N\,m]", "{:.3f}", "min"),
    "tau_L1": (r"$\|\tau\|_{L_1}$ [N\,m\,s]", "{:.3f}", "min"),
    "tau_L2sq": (r"$\|\tau\|_{L_2}^2$ [N$^2$m$^2$s]", "{:.4f}", "min"),
    "TV_tau": (r"TV($\tau$) [N\,m]", "{:.2f}", "min"),
    "taudot_max": (r"$\|\dot\tau\|_{\max}$ [N\,m/s]", "{:.1f}", "min"),
    "pos_rmse": (r"pos. RMSE [m]", "{:.3f}", "min"),
    "pos_max": (r"pos. max exc. [m]", "{:.3f}", "min"),
    "alt_loss": (r"altitude loss [m]", "{:.2f}", "min"),
    "recovery_mean": (r"mean recovery [s]", "{:.2f}", "min"),
    "recovery_max": (r"max recovery [s]", "{:.2f}", "min"),
    "sat_frac": (r"saturation [\%]", "{:.1f}", "min"),
}
CONTROLLER_LABELS = {"lipschitz": "Proposed", "lipschitz_ff1": r"Proposed ($\dot\Omega_d=0$)", "lipschitz_ff0": r"Proposed ($\Omega_d=\dot\Omega_d=0$)", "native": "PX4 native", "pd": "PD", "ftsmc": "QFTSMC",
                     "ftsmc_bl": "QFTSMC (b.l.)", "lipschitz_half": r"Proposed ($A=\pi/4$)"}


def latex_table(rows: dict[str, dict], metrics: list[str], caption: str, label: str, note: str = "") -> str:
    """rows: {controller: {metric: value}} -> booktabs table, best value in bold."""
    ctrls = [c for c in ["lipschitz", "lipschitz_ff1", "lipschitz_ff0", "lipschitz_half", "native", "pd", "ftsmc", "ftsmc_bl"] if c in rows]
    out = [r"\begin{table}[t]", r"\centering", rf"\caption{{{caption}}}", rf"\label{{{label}}}",
           r"\begin{tabular}{l" + "r" * len(ctrls) + "}", r"\toprule",
           "Metric & " + " & ".join(CONTROLLER_LABELS[c] for c in ctrls) + r" \\", r"\midrule"]
    for m in metrics:
        lab, fmt, best = METRIC_LABELS[m]
        vals = [rows[c].get(m, float("nan")) for c in ctrls]
        finite = [v for v in vals if v == v]
        b = (min(finite) if best == "min" else max(finite)) if finite else None
        cells = []
        for v in vals:
            s = fmt.format(v) if v == v else "--"
            cells.append(rf"\textbf{{{s}}}" if (b is not None and v == b) else s)
        out.append(lab + " & " + " & ".join(cells) + r" \\")
    out += [r"\bottomrule", r"\end{tabular}"]
    if note:
        out.append(rf"\\[2pt]\footnotesize {note}")
    out.append(r"\end{table}")
    return "\n".join(out) + "\n"
