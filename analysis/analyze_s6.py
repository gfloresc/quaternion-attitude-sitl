#!/usr/bin/env python3
"""S6 analysis: slung load (0.2 kg on a 0.6 m cable under the centre of mass) while the vehicle
moves 2 m and back.  For logs/s6/<controller>.ulg: |q_e| against the attitude setpoint of the
(identical) PX4 position loop, |Omega|, torque, over the window of the motion profile.
Outputs analysis/out/s6_metrics.json, s6_table.tex, s6_<controller>.npz.

Usage: python3 analysis/analyze_s6.py
"""
import glob, json, sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ulog_tools import Log, quat_error, interp_quat, interp_rows, ROOT
from metrics_common import torque_metrics, latex_table, METRIC_LABELS

OUT = ROOT / "analysis" / "out"


def analyze(ulg: Path, info: dict):
    L = Log(ulg); t0 = float(info["t_sim_start"]); T = float(info["duration"])
    tg, w = L.rates(); m = (tg >= t0) & (tg <= t0 + T); t = tg[m] - t0; wn = np.linalg.norm(w[m], axis=1)
    ta, q = L.attitude(); ts, qsp = L.att_setpoint()
    Qe = quat_error(interp_quat(ta, q, tg[m]), interp_quat(ts, qsp, tg[m])); qv = np.linalg.norm(Qe[:, 1:], axis=1)
    tt, tau = L.torque_nm(); mt = (tt >= t0) & (tt <= t0 + T); tt = tt[mt] - t0; tau = tau[mt]
    tp, p = L.position(); P = interp_rows(tp, p, tg[m])
    sat = 0.0
    if L.has("quat_att_control_status"):
        st = L.status(); ms = (st["t"] >= t0) & (st["t"] <= t0 + T); sat = 100.0 * st["saturated"][ms].mean()
    res = dict(qv_rms=float(np.sqrt(np.mean(qv ** 2))), qv_peak=float(qv.max()), qv_peak_deg=float(np.degrees(2 * np.arcsin(qv.max()))),
               qv_L1=float(np.trapezoid(qv, t)), w_max=float(wn.max()), sat_frac=float(sat), rate_hz=float((len(t) - 1) / (t[-1] - t[0])),
               alt_dev=float(np.abs(P[:, 2] - P[0, 2]).max()))
    res.update(torque_metrics(tt, tau))
    np.savez(OUT / f"s6_{ulg.stem}.npz", t=t, qv=qv, wn=wn, t_tau=tt, tau=tau, Qe=Qe, P=P)
    return res


def main():
    OUT.mkdir(parents=True, exist_ok=True)
    runs = {}
    for f in sorted(glob.glob(str(ROOT / "logs/s6/*.ulg"))):
        info = json.load(open(Path(f).with_name(Path(f).stem + "_run.json")))
        if "error" in info:
            print("skip (failed run)", f); continue
        r = analyze(Path(f), info); runs[Path(f).stem] = r
        print(f"{Path(f).stem:14s} |qe| rms {r['qv_rms']:.4f} peak {r['qv_peak']:.4f} ({r['qv_peak_deg']:.1f} deg)  tau_max {r['tau_max']:.3f} "
              f"TV {r['TV_tau']:.1f} taudot {r['taudot_max']:.0f}  sat {r['sat_frac']:.1f}%  alt dev {r['alt_dev']:.2f} m")
    json.dump(runs, open(OUT / "s6_metrics.json", "w"), indent=2)
    METRIC_LABELS["qv_rms"] = (r"$\|q_e\|$ RMS", "{:.4f}", "min")
    if runs:
        open(OUT / "s6_table.tex", "w").write(latex_table(runs, ["qv_rms", "qv_peak", "qv_L1", "w_max", "tau_max", "tau_L1", "tau_L2sq", "TV_tau", "taudot_max", "sat_frac"],
            r"S6: slung load (0.2\,kg, 0.6\,m cable) during a 2\,m out-and-back motion, x500 SITL.", "tab:s6",
            "Attitude error against the attitude setpoint of the (identical) PX4 position loop."))
    print("wrote", OUT / "s6_metrics.json")


if __name__ == "__main__":
    main()
