#!/usr/bin/env python3
"""S5 analysis: analytic attitude tracking (the paper's tracking reference, Theorem 2).

For logs/s5/<controller>.ulg the reference Q_d(t), Omega_d(t) is evaluated analytically on
the log time base.  Custom modules: the reference clock is the module's own (status.ref_time),
so Q_e, Omega~ and the torque are exactly what the law used.  PX4 native: the same Q_d(t) was
streamed at 50 Hz; its start instant is fitted to the logged attitude setpoint, and
Q_e = Q_d^-1 * Q, Omega~ = Omega - R_e^T Omega_d are computed with the same definitions.

The "steady" metrics use t >= 2 s (after the start transient: the reference starts with
|Omega_d(0)| = 3.6 rad/s while the vehicle hovers at rest).  A Python closed loop of the same
law on the ideal rigid body (reference/controller_torres.py, no actuator model) is simulated
for comparison (analysis/out/s5_python.npz).

Usage: python3 analysis/analyze_s5.py
"""
import glob, json, sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ulog_tools import Log, quat_error, interp_quat, interp_rows, rotmat, qmul, qnorm, ROOT
from metrics_common import torque_metrics, latex_table, METRIC_LABELS

OUT = ROOT / "analysis" / "out"
T_STEADY = 2.0


def reference(t, A, om, q0):
    """Q_d (N x 4), Omega_d, dOmega_d (N x 3) of the paper's tracking reference on top of q0."""
    pz = A * np.sin(om * t); py = 0.5 * A * np.sin(2 * om * t)
    pz_d = A * om * np.cos(om * t); py_d = A * om * np.cos(2 * om * t)
    pz_dd = -A * om ** 2 * np.sin(om * t); py_dd = -2 * A * om ** 2 * np.sin(2 * om * t)
    z = np.zeros_like(t)
    Qz = np.column_stack([np.cos(pz / 2), z, z, np.sin(pz / 2)]); Qy = np.column_stack([np.cos(py / 2), z, np.sin(py / 2), z])
    Qd = qnorm(qmul(qmul(np.tile(q0, (len(t), 1)), Qz), Qy))
    Wd = np.column_stack([-pz_d * np.sin(py), py_d, pz_d * np.cos(py)])
    Wdd = np.column_stack([-pz_dd * np.sin(py) - pz_d * np.cos(py) * py_d, py_dd, pz_dd * np.cos(py) - pz_d * np.sin(py) * py_d])
    return Qd, Wd, Wdd


def analyze(ulg: Path, info: dict):
    L = Log(ulg); A = float(info["amp"]); om = float(info["om"]); T = float(info["duration"])
    tg, w = L.rates(); ta, q = L.attitude(); ts, qsp = L.att_setpoint()
    custom = False
    if L.has("quat_att_control_status"):
        st = L.status(); custom = bool((st["ref_time"] >= 0).any())
    if custom:
        m = st["ref_time"] >= 0
        t0 = float(st["t"][m][0] - st["ref_time"][m][0])
        q0 = np.array([st[f"q_d[{i}]"][m][0] for i in range(4)])    # Q_d(0) = attitude setpoint at the start
    else:
        # native: fit the start instant of the streamed reference to the logged setpoint
        ta0 = float(info["t_sim_start_approx"])
        q0 = interp_quat(ts, qsp, np.array([ta0 - 0.3]))[0]
        k = (ts > ta0 - 0.2) & (ts < ta0 + T - 0.2)
        best = (1e9, ta0)
        for cand in np.arange(ta0 - 0.3, ta0 + 0.5, 0.002):
            Qd, _, _ = reference(ts[k] - cand, A, om, q0)
            e = np.mean(np.linalg.norm(quat_error(qsp[k], Qd)[:, 1:], axis=1) ** 2)
            if e < best[0]:
                best = (e, cand)
        t0 = float(best[1])
    m = (tg >= t0) & (tg <= t0 + T); t = tg[m] - t0; W = w[m]
    Q = interp_quat(ta, q, tg[m])
    Qd, Wd, Wdd = reference(t, A, om, q0)
    Qe = quat_error(Q, Qd); qv = np.linalg.norm(Qe[:, 1:], axis=1)
    Re = rotmat(Qe); Wt = W - np.einsum("nji,nj->ni", Re, Wd); wn = np.linalg.norm(Wt, axis=1)
    tt, tau = L.torque_nm(); mt = (tt >= t0) & (tt <= t0 + T); tt = tt[mt] - t0; tau = tau[mt]
    sat = 0.0; V = np.zeros(0); tV = np.zeros(0)
    if custom:
        ms = (st["t"] >= t0) & (st["t"] <= t0 + T); sat = 100.0 * st["saturated"][ms].mean()
        tV = st["t"][ms] - t0; V = st["lyapunov"][ms]
    s = t >= T_STEADY
    res = dict(qv_rms=float(np.sqrt(np.mean(qv ** 2))), qv_peak=float(qv.max()),
               qv_rms_ss=float(np.sqrt(np.mean(qv[s] ** 2))), qv_peak_ss=float(qv[s].max()),
               qv_peak_ss_deg=float(np.degrees(2 * np.arcsin(qv[s].max()))), qv_rms_ss_deg=float(np.degrees(2 * np.arcsin(np.sqrt(np.mean(qv[s] ** 2))))),
               qv_L1=float(np.trapezoid(qv, t)), wt_rms_ss=float(np.sqrt(np.mean(wn[s] ** 2))), wt_max=float(wn.max()),
               sat_frac=float(sat), rate_hz=float((len(t) - 1) / (t[-1] - t[0])), t0=t0, duration=T,
               wd_max=float(np.linalg.norm(Wd, axis=1).max()), wdd_max=float(np.linalg.norm(Wdd, axis=1).max()))
    # time to enter (and stay in) the steady band: 1.2 x the steady peak
    above = np.where(qv > 1.2 * res["qv_peak_ss"])[0]
    res["t_conv"] = (float(t[above[-1] + 1]) if len(above) and above[-1] + 1 < len(t) else 0.0) if res["qv_peak_ss"] < 0.2 else float("nan")   # nan: no convergence to a small band
    res.update(torque_metrics(tt, tau))
    tp, p = L.position(); P = interp_rows(tp, p, tg[m]); res["alt_dev"] = float(np.abs(P[:, 2] - P[0, 2]).max()); res["drift"] = float(np.linalg.norm(P[-1, :2] - P[0, :2]))
    np.savez(OUT / f"s5_{ulg.stem}.npz", t=t, qv=qv, wn=wn, t_tau=tt, tau=tau, Qe=Qe, Wt=Wt, Wd=Wd, tV=tV, V=V, P=P, alt=-P[:, 2])
    return res


def python_ideal(A, om, T):
    """Closed loop of the same law on the ideal rigid body (no motors, no estimator)."""
    cache = OUT / "s5_python.npz"
    if cache.exists():
        return
    sys.path.insert(0, str(ROOT / "reference"))
    import controller_torres as ct
    c = ct.TorresConfig(J=np.diag([0.02166666666666667, 0.02166666666666667, 0.04]))
    c.k1, c.k3, c.k4, c.kap, c.b = 0.05, 2.0, 0.35, 0.3, 0.05
    c.tau_clip = 1.3; c.dt, c.stride = 2e-4, 5; c.T = T
    assert abs(A - np.pi / 2) < 1e-3 and abs(om - 1.6) < 1e-6, "controller_torres.desired() is the paper reference"
    t, Q, O = ct.simulate(ct.rhs_trk, np.array([1.0, 0, 0, 0]), np.zeros(3), c, False)
    qv = np.zeros(len(t)); tau = np.zeros((len(t), 3)); wn = np.zeros(len(t))
    for k in range(len(t)):
        u, Qe, Ot = ct.ctrl_trk(Q[k], O[k], t[k], c); qv[k] = np.linalg.norm(Qe[1:]); tau[k] = u; wn[k] = np.linalg.norm(Ot)
    np.savez(cache, t=t, qv=qv, tau=tau, t_tau=t, wn=wn)


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    runs = {}
    for f in sorted(glob.glob(str(ROOT / "logs/s5/*.ulg"))):
        info = json.load(open(Path(f).with_name(Path(f).stem + "_run.json")))
        if "error" in info:
            print("skip (failed run)", f); continue
        r = analyze(Path(f), info); runs[Path(f).stem] = r
        print(f"{Path(f).stem:14s} |qe| rms/peak all {r['qv_rms']:.4f}/{r['qv_peak']:.4f}  steady {r['qv_rms_ss']:.4f}/{r['qv_peak_ss']:.4f} ({r['qv_peak_ss_deg']:.1f} deg)"
              f"  t_conv {r['t_conv']:.2f}  |W~| rms ss {r['wt_rms_ss']:.3f}  tau_max {r['tau_max']:.3f} TV {r['TV_tau']:.1f}  sat {r['sat_frac']:.1f}%  alt dev {r['alt_dev']:.1f} m")
    json.dump(runs, open(OUT / "s5_metrics.json", "w"), indent=2)
    if runs:
        r0 = next(iter(runs.values())); python_ideal(np.pi / 2, 1.6, r0["duration"])
    METRIC_LABELS.update({"qv_rms_ss": (r"$\|q_e\|$ RMS, $t\ge2$\,s", "{:.4f}", "min"), "qv_peak_ss": (r"$\|q_e\|_{\max}$, $t\ge2$\,s", "{:.4f}", "min"),
                          "qv_rms": (r"$\|q_e\|$ RMS", "{:.4f}", "min"), "t_conv": (r"$t_{\mathrm{conv}}$ [s]", "{:.2f}", "min"),
                          "wt_rms_ss": (r"$\|\tilde\Omega\|$ RMS, $t\ge2$\,s [rad/s]", "{:.3f}", "min")})
    metrics = ["qv_rms_ss", "qv_peak_ss", "t_conv", "qv_rms", "qv_peak", "qv_L1", "wt_rms_ss", "tau_max", "tau_L1", "tau_L2sq", "TV_tau", "taudot_max", "sat_frac"]
    if runs:
        tex = latex_table(runs, metrics, r"S5: analytic tracking reference of the paper (yaw $\pm90^\circ$, pitch $\pm45^\circ$, $\omega=1.6$\,rad/s), 3 periods, x500 SITL.",
                          "tab:s5", "Custom modules: exact $\\Omega_d$, $\\dot\\Omega_d$ generated in the module; PX4 native: the same $Q_d(t)$ streamed at 50\\,Hz.")
        open(OUT / "s5_table.tex", "w").write(tex)
    print("wrote", OUT / "s5_metrics.json")


if __name__ == "__main__":
    main()
