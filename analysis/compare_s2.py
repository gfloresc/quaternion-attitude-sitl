#!/usr/bin/env python3
"""S2 check (SPEC Sec. 13, item 3): SITL large-angle recovery vs the Python closed-loop
reference reference/reference/reference_x500.csv (regulation branch).

For a run logs/s2/<controller>_<angle>.ulg:
  - find the setpoint step (q_d jumps to level), take it as t = 0;
  - compute |q_e|, |Omega~|, tau [N m] from the log (error vs the *commanded* setpoint);
  - report t_s(5 %) of |q_e|, peak |tau_i|, (delta, rho) at the step, altitude loss;
  - print the same numbers for the reference and save a quick-look PNG.

Usage: python3 analysis/compare_s2.py logs/s2/lipschitz_90.ulg [--ref reference/reference/reference_x500.csv]
"""
import argparse, json, sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ulog_tools import Log, quat_error, interp_quat, interp_rows, principal_angle, rotmat, ROOT

sys.path.insert(0, str(ROOT / "reference"))
from metrics import settling_time  # noqa: E402  (same definition as the paper)


def find_step(t_sp, q_sp, angle_deg):
    """Index of the first setpoint sample back at level after the setpoint held the roll angle."""
    w, x, y, z = q_sp.T
    roll = np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    big = np.where(np.abs(roll) > 0.7 * abs(angle_deg))[0]
    if len(big) == 0:
        raise RuntimeError("no large-angle setpoint found")
    return big[-1] + 1


def analyze(ulg, angle_deg, window=4.0, qv_tol=0.05):
    L = Log(ulg)
    t_att, q = L.attitude()
    t_w, w = L.rates()
    t_sp, q_sp = L.att_setpoint()
    k = find_step(t_sp, q_sp, angle_deg)
    t0 = t_sp[k]
    q_d = q_sp[k]  # level setpoint held during the recovery
    # the regulation window ends when the setpoint changes again (braking / position hold)
    qe_sp = quat_error(q_sp[k:], np.tile(q_d, (len(q_sp) - k, 1)))
    moved = np.where(principal_angle(qe_sp) > np.radians(3.0))[0]
    if len(moved):
        window = min(window, t_sp[k + moved[0]] - t0)
    # resample attitude on the gyro time base within the window
    m = (t_w >= t0 - 0.02) & (t_w <= t0 + window)
    t = t_w[m]; W = w[m]
    Q = interp_quat(t_att, q, t)
    Qe = quat_error(Q, np.tile(q_d, (len(t), 1)))
    qv = np.linalg.norm(Qe[:, 1:], axis=1)
    # Omega_d = 0 during the recovery (constant setpoint) -> Omega~ = Omega
    wn = np.linalg.norm(W, axis=1)
    t_tau, tau = L.torque_nm()
    mt = (t_tau >= t0 - 0.02) & (t_tau <= t0 + window)
    tau_w = tau[mt]; t_tau_w = t_tau[mt] - t0
    # state at the step
    i0 = np.searchsorted(t, t0)
    delta = Qe[i0, 0]; rho = wn[i0]
    ts = settling_time(t - t0, qv, qv_tol)
    tp, p = L.position()
    mp = (tp >= t0) & (tp <= t0 + window)
    alt_loss = (p[mp, 2].max() - p[np.searchsorted(tp, t0), 2])  # NED z down: positive = loss
    sat = 0
    if L.has("quat_att_control_status"):
        st = L.status(); ms = (st["t"] >= t0) & (st["t"] <= t0 + window); sat = int(st["saturated"][ms].sum())
    res = dict(ulog=str(ulg), t_step=float(t0), window_s=float(window), delta_q0e=float(delta), angle0_deg=float(np.degrees(2 * np.arccos(np.clip(abs(delta), 0, 1)))),
               rho_rad_s=float(rho), ts_5pct_s=float(ts), peak_tau_i=float(np.abs(tau_w).max()),
               peak_tau_axes=np.abs(tau_w).max(axis=0).tolist(), peak_rate=float(wn.max()),
               alt_loss_m=float(alt_loss), saturated_samples=sat, qv_final=float(qv[-1]),
               rate_hz=float((len(t) - 1) / (t[-1] - t[0])))
    return res, (t - t0, qv, wn, t_tau_w, tau_w)


def reference(path, qv_tol=0.05):
    import csv
    rows = [r for r in csv.DictReader(open(path)) if r["run"] == "reg"]
    t = np.array([float(r["t"]) for r in rows])
    qe = np.array([[float(r[f"qe{i}"]) for i in range(4)] for r in rows])
    wt = np.array([[float(r[f"wt{i}"]) for i in (1, 2, 3)] for r in rows])
    tau = np.array([[float(r[f"tau{i}"]) for i in (1, 2, 3)] for r in rows])
    qv = np.linalg.norm(qe[:, 1:], axis=1); wn = np.linalg.norm(wt, axis=1)
    res = dict(delta_q0e=float(qe[0, 0]), angle0_deg=float(np.degrees(2 * np.arccos(qe[0, 0]))), rho_rad_s=float(wn[0]),
               ts_5pct_s=float(settling_time(t, qv, qv_tol)), peak_tau_i=float(np.abs(tau).max()),
               peak_tau_axes=np.abs(tau).max(axis=0).tolist(), peak_rate=float(wn.max()), qv_final=float(qv[-1]))
    return res, (t, qv, wn, t, tau)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ulg")
    ap.add_argument("--angle", type=float, default=None, help="initial angle (default: from the run json)")
    ap.add_argument("--ref", default=str(ROOT / "reference/reference/reference_x500.csv"))
    ap.add_argument("--png", default=None)
    a = ap.parse_args()
    ulg = Path(a.ulg)
    angle = a.angle
    if angle is None:
        js = ulg.with_name(ulg.stem + "_run.json")
        angle = json.load(open(js))["angle_deg"] if js.exists() else 90.0
    res, sig = analyze(ulg, angle)
    ref, rsig = reference(a.ref)
    print(f"{'quantity':22s} {'SITL':>12s} {'reference':>12s}")
    for k in ["angle0_deg", "delta_q0e", "rho_rad_s", "ts_5pct_s", "peak_tau_i", "peak_rate", "qv_final"]:
        print(f"{k:22s} {res[k]:12.4f} {ref[k]:12.4f}")
    print(f"{'peak_tau_axes':22s} {np.round(res['peak_tau_axes'],3)}  {np.round(ref['peak_tau_axes'],3)}")
    print(f"altitude loss {res['alt_loss_m']:.2f} m (regulation window {res['window_s']:.2f} s), saturated samples {res['saturated_samples']}, log rate {res['rate_hz']:.0f} Hz, step at t={res['t_step']:.2f} s")
    out = ulg.with_name(ulg.stem + "_s2cmp.json")
    json.dump(dict(sitl=res, reference=ref), open(out, "w"), indent=2)
    png = a.png or str(ulg.with_name(ulg.stem + "_s2cmp.png"))
    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(3, 1, figsize=(7, 8), sharex=True)
    ax[0].plot(sig[0], sig[1], "k", label="SITL"); ax[0].plot(rsig[0], rsig[1], "--", color="#0072BD", label="reference"); ax[0].set_ylabel("|q_e|"); ax[0].legend()
    ax[1].plot(sig[0], sig[2], "k"); ax[1].plot(rsig[0], rsig[2], "--", color="#0072BD"); ax[1].set_ylabel("|Omega~| [rad/s]")
    for i, c in enumerate(["k", "#0072BD", "#7A7A7A"]):
        ax[2].plot(sig[3], sig[4][:, i], color=c, label=f"tau{i+1} SITL"); ax[2].plot(rsig[3], rsig[4][:, i], "--", color=c, lw=0.8)
    ax[2].set_ylabel("tau [N m]"); ax[2].set_xlabel("t [s]"); ax[2].legend(fontsize=7); ax[2].set_xlim(-0.1, 4)
    for x in ax: x.grid(alpha=0.4)
    fig.tight_layout(); fig.savefig(png, dpi=120)
    print("wrote", out, png)


if __name__ == "__main__":
    main()
