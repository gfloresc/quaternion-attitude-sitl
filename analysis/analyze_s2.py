#!/usr/bin/env python3
"""S2 analysis: large-angle recovery (SPEC Sec. 8 S2), all logs/s2/<controller>_<angle>.ulg.

Per run: step detection (setpoint back to level), regulation window until the setpoint
changes again, |q_e|, |Omega| (Omega_d = 0), tau [N m], (delta, rho) at the step, (59)
check with the proposed gains, altitude loss in the window, Sec. 9 metrics.
Outputs: analysis/out/s2_metrics.json, s2_table_<angle>.tex, s2_<controller>_<angle>.npz

Usage: python3 analysis/analyze_s2.py
"""
import glob, json, math, re, sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ulog_tools import Log, quat_error, interp_quat, interp_rows, principal_angle, ROOT
from metrics_common import attitude_metrics, torque_metrics, latex_table, METRIC_LABELS
from gains import conditions

OUT = ROOT / "analysis" / "out"
SC = "s2"
GAINS = yaml.safe_load(open(ROOT / "scenarios" / "gains.yaml"))


def find_step(t_sp, q_sp, angle_deg):
    w, x, y, z = q_sp.T
    roll = np.degrees(np.arctan2(2 * (w * x + y * z), 1 - 2 * (x * x + y * y)))
    big = np.where(np.abs(roll) > 0.7 * abs(angle_deg))[0]
    if len(big) == 0:
        raise RuntimeError("no large-angle setpoint found")
    return big[-1] + 1


def analyze(ulg: Path, angle_deg: float, window_max=4.0):
    L = Log(ulg)
    t_att, q = L.attitude(); t_w, w = L.rates(); t_sp, q_sp = L.att_setpoint()
    k = find_step(t_sp, q_sp, angle_deg); t0 = t_sp[k]; q_d = q_sp[k]
    qe_sp = quat_error(q_sp[k:], np.tile(q_d, (len(q_sp) - k, 1)))
    moved = np.where(principal_angle(qe_sp) > np.radians(3.0))[0]
    window = min(window_max, t_sp[k + moved[0]] - t0) if len(moved) else window_max
    # ... or when the thrust setpoint leaves hover (braking phase at full thrust)
    tth = L.t("vehicle_thrust_setpoint"); th = L.f("vehicle_thrust_setpoint", "xyz[2]")
    mth = (tth > t0 + 0.2) & (np.abs(th - th[np.searchsorted(tth, t0 + 0.1)]) > 0.1)
    if mth.any():
        window = min(window, tth[np.argmax(mth)] - t0)
    m = (t_w >= t0) & (t_w <= t0 + window)
    t = t_w[m]; W = w[m]; Q = interp_quat(t_att, q, t)
    Qe = quat_error(Q, np.tile(q_d, (len(t), 1))); qv = np.linalg.norm(Qe[:, 1:], axis=1); wn = np.linalg.norm(W, axis=1)
    tt, tau = L.torque_nm(); mt = (tt >= t0) & (tt <= t0 + window); tt = tt[mt]; tau = tau[mt]
    tp, p = L.position(); P = interp_rows(tp, p, t)
    res = attitude_metrics(t, qv, wn, t_ref=t0, qv_tol=0.05 * qv[0])
    res.update(torque_metrics(tt, tau))
    res["ts_abs005"] = float(__import__("metrics_common").settling_time(t - t0, qv, 0.05))
    res["delta_q0e"] = float(Qe[0, 0]); res["angle0_deg"] = float(math.degrees(2 * math.acos(min(1.0, abs(Qe[0, 0])))))
    res["rho"] = float(wn[0]); res["alt_loss"] = float(P[:, 2].max() - P[0, 2]); res["window_s"] = float(window)
    res["rate_hz"] = float((len(t) - 1) / (t[-1] - t[0])); res["t_step"] = float(t0)
    res["sat_frac"] = 0.0
    if L.has("quat_att_control_status"):
        st = L.status(); ms = (st["t"] >= t0) & (st["t"] <= t0 + window); res["sat_frac"] = float(100.0 * st["saturated"][ms].mean())
    g = GAINS["controllers"]["lipschitz"]; c = GAINS["common"]
    cond = conditions((c["MC_QA_JXX"], c["MC_QA_JYY"], c["MC_QA_JZZ"]), g["MC_QL_K1"], g["MC_QL_K3"], g["MC_QL_K4"], g["MC_QL_KAPPA"],
                      g["MC_QL_B"], 0.05, 0.05, (1, 1, 1, 1), res["delta_q0e"], res["rho"])
    res["k3_min_59"] = cond["k3_min_59"]; res["barrier_ok"] = bool(g["MC_QL_K3"] > cond["k3_min_59"])
    np.savez(OUT / f"{SC}_{ulg.stem}.npz", t=t - t0, qv=qv, wn=wn, t_tau=tt - t0, tau=tau, alt=-P[:, 2], Qe=Qe, W=W)
    return res


def main():
    import argparse
    ap = argparse.ArgumentParser(); ap.add_argument("--scenario", default="s2", help="logs/<scenario> (s2, or s2_cam: the re-run with the centred camera for the video)")
    global SC
    SC = ap.parse_args().scenario
    OUT.mkdir(parents=True, exist_ok=True)
    runs = {}
    for f in sorted(glob.glob(str(ROOT / f"logs/{SC}/*.ulg"))):
        mm = re.match(r"(.+?)_(\d+)(?:_(.+))?$", Path(f).stem)
        if not mm:
            continue
        ctrl, ang, tag = mm.group(1), int(mm.group(2)), mm.group(3)
        if tag:
            continue
        try:
            r = analyze(Path(f), ang)
        except Exception as e:
            print("skip", f, e); continue
        runs.setdefault(ang, {})[ctrl] = r
        print(f"{ctrl:10s} {ang:4d} deg: delta {r['delta_q0e']:.3f} ({r['angle0_deg']:.1f} deg) rho {r['rho']:.2f}  ts(5%) {r['ts_5pct']:.2f} s  "
              f"ts(|qe|<0.05) {r['ts_abs005']:.2f}  tau_max {r['tau_max']:.3f}  w_max {r['w_max']:.2f}  alt loss {r['alt_loss']:.1f} m  "
              f"sat {r['sat_frac']:.1f}%  (59): k3 > {r['k3_min_59']:.4f} {'OK' if r['barrier_ok'] else 'FAIL'}  window {r['window_s']:.2f} s")
    json.dump(runs, open(OUT / f"{SC}_metrics.json", "w"), indent=2)
    if SC != "s2":
        return
    METRIC_LABELS["ts_abs005"] = (r"$t_s$ ($\|q_e\|<0.05$) [s]", "{:.2f}", "min")
    METRIC_LABELS["rho"] = (r"$\rho=\|\Omega(0)\|$ [rad/s]", "{:.2f}", "none")
    METRIC_LABELS["delta_q0e"] = (r"$\delta=q_{0e}(0)$", "{:.3f}", "none")
    metrics = ["delta_q0e", "rho", "ts_5pct", "ts_abs005", "qv_L1", "ITAE", "w_max", "w_L2sq", "qv_final",
               "tau_max", "tau_L1", "tau_L2sq", "TV_tau", "taudot_max", "alt_loss", "sat_frac"]
    for ang, rows in runs.items():
        rate = np.mean([r["rate_hz"] for r in rows.values()])
        tex = latex_table(rows, metrics, f"S2: recovery from {ang}$^\\circ$ roll (thrust = hover), x500 SITL.", f"tab:s2_{ang}",
                          f"Log/control rate {rate:.0f} Hz; window = regulation phase ({np.mean([r['window_s'] for r in rows.values()]):.1f} s). "
                          "Altitude loss over the window (the vehicle falls while tilted).")
        open(OUT / f"s2_table_{ang}.tex", "w").write(tex)
    print("wrote", OUT / "s2_metrics.json")


if __name__ == "__main__":
    main()
