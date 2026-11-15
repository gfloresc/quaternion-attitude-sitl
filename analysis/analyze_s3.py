#!/usr/bin/env python3
"""S3 analysis: figure-eight tracking (SPEC Sec. 8 S3). For logs/s3/<controller>_T<period>.ulg:
window = recorded laps (from the run JSON wall times mapped to sim time through the
offboard setpoint stream), |q_e| vs the commanded attitude setpoint, |Omega~| with the
controller's Omega_d (status) or zero (native), tau, position tracking error vs the
position setpoint, torque smoothness.  Outputs analysis/out/s3_metrics.json,
s3_table_T<period>.tex, s3_<controller>_T<period>.npz.

Usage: python3 analysis/analyze_s3.py
"""
import glob, json, re, sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ulog_tools import Log, quat_error, interp_quat, interp_rows, rotmat, ROOT
from metrics_common import attitude_metrics, torque_metrics, position_metrics, latex_table

OUT = ROOT / "analysis" / "out"
SC = "s3"


def analyze(ulg: Path, info: dict):
    L = Log(ulg)
    T = float(info["period"]); laps = int(info["laps"])
    # position setpoint stream: the figure-eight starts when the setpoint leaves the hover point
    t_fig0 = float(info["t_sim_start"])          # start of the figure-eight (sim time, from the runner)
    t_a, t_b = t_fig0 + T, t_fig0 + T + laps * T   # recorded laps (after the ramp-up lap)
    tg, w = L.rates(); m = (tg >= t_a) & (tg <= t_b); t = tg[m]; W = w[m]
    ta, q = L.attitude(); Q = interp_quat(ta, q, t)
    ts, qsp = L.att_setpoint(); Qd = interp_quat(ts, qsp, t)
    Qe = quat_error(Q, Qd); qv = np.linalg.norm(Qe[:, 1:], axis=1)
    # |Omega| (not |Omega~|) for every controller: the native cascade has no Omega_d and the
    # custom modules' Omega_d is a noisy derivative of the setpoint, so |Omega| is the only
    # rate measure comparable across the rows (SPEC Sec. 10 allows either)
    sat = 0.0
    if L.has("quat_att_control_status"):
        st = L.status(); ms = (st["t"] >= t_a) & (st["t"] <= t_b); sat = 100.0 * st["saturated"][ms].mean()
    wt = W; wn = np.linalg.norm(W, axis=1)
    tt, tau = L.torque_nm(); mt = (tt >= t_a) & (tt <= t_b); tt = tt[mt]; tau = tau[mt]
    tp, p = L.position(); P = interp_rows(tp, p, t)
    # commanded trajectory (exact, 50 Hz) from the run's reference CSV, on the sim-time base
    ref = np.loadtxt(ulg.with_name(ulg.stem + "_ref.csv"), delimiter=",", skiprows=1, ndmin=2)
    Pref = interp_rows(ref[:, 0] + info["t_sim_start"], ref[:, 1:4], t)
    res = attitude_metrics(t, qv, wn, t_ref=t_a, qv_tol=0.02)
    res.update(torque_metrics(tt, tau)); res.update(position_metrics(t, P, Pref))
    res["qv_rms"] = float(np.sqrt(np.mean(qv ** 2))); res["qv_peak_deg"] = float(np.degrees(2 * np.arcsin(min(1, qv.max()))))
    res["sat_frac"] = float(sat); res["rate_hz"] = float((len(t) - 1) / (t[-1] - t[0])); res["window"] = [float(t_a), float(t_b)]
    res["speed_max"] = float(np.linalg.norm(np.gradient(Pref, t, axis=0), axis=1).max())
    np.savez(OUT / f"{SC}_{ulg.stem}.npz", t=t - t_a, qv=qv, wn=wn, t_tau=tt - t_a, tau=tau, pos_err=np.linalg.norm(P - Pref, axis=1),
             P=P, Pref=Pref, Qe=Qe)
    return res


def main():
    import argparse
    ap = argparse.ArgumentParser(); ap.add_argument("--scenario", default="s3", help="logs/<scenario> (s3, or s3_top: the fixed-camera re-run for the video)")
    global SC
    SC = ap.parse_args().scenario
    OUT.mkdir(parents=True, exist_ok=True)
    runs = {}
    for f in sorted(glob.glob(str(ROOT / f"logs/{SC}/*.ulg"))):
        mm = re.match(r"(.+?)_T(\d+)(_yawhold)?$", Path(f).stem)
        if not mm:
            continue
        ctrl, per = mm.group(1), int(mm.group(2))
        key = f"{per}" + ("_yawhold" if mm.group(3) else "")
        info = json.load(open(Path(f).with_name(Path(f).stem + "_run.json")))
        if "error" in info:
            print("skip (failed run)", f); continue
        try:
            r = analyze(Path(f), info)
        except Exception as e:
            print("skip", f, e); continue
        runs.setdefault(key, {})[ctrl] = r
        print(f"{ctrl:10s} T={key}: |qe| rms {r['qv_rms']:.4f} peak {r['qv_peak']:.4f} ({r['qv_peak_deg']:.1f} deg)  L1 {r['qv_L1']:.3f}  "
              f"pos rmse/max {r['pos_rmse']:.3f}/{r['pos_max']:.3f} m  tau_max {r['tau_max']:.3f} TV {r['TV_tau']:.1f} taudot {r['taudot_max']:.0f}  sat {r['sat_frac']:.1f}%  vmax {r['speed_max']:.2f} m/s")
    json.dump(runs, open(OUT / f"{SC}_metrics.json", "w"), indent=2)
    if SC != "s3":
        return
    from metrics_common import METRIC_LABELS
    METRIC_LABELS["qv_rms"] = (r"$\|q_e\|$ RMS", "{:.4f}", "min")
    metrics = ["qv_rms", "qv_peak", "qv_L1", "qv_L2sq", "w_max", "tau_max", "tau_L1", "tau_L2sq", "TV_tau", "taudot_max", "pos_rmse", "pos_max", "sat_frac"]
    for key, rows in runs.items():
        rate = np.mean([r["rate_hz"] for r in rows.values()])
        per = key.split("_")[0]; yawtxt = "yaw held" if "yawhold" in key else "yaw along the velocity heading (rate-limited to 60\\,deg/s)"
        tex = latex_table(rows, metrics, f"S3: figure-eight 4\\,m$\\times$2\\,m, period {per}\\,s, {yawtxt}, {int(rows[next(iter(rows))]['window'][1]-rows[next(iter(rows))]['window'][0])}\\,s window, x500 SITL.",
                          f"tab:s3_T{key}", f"Log/control rate {rate:.0f} Hz; attitude error vs the attitude setpoint of the (identical) PX4 position loop; position error vs the commanded trajectory.")
        open(OUT / f"s3_table_T{key}.tex", "w").write(tex)
    print("wrote", OUT / "s3_metrics.json")


if __name__ == "__main__":
    main()
