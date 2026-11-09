#!/usr/bin/env python3
"""S1 / S4 analysis: hover under torque disturbances (SPEC Sec. 8 S1) or payload shift (S4), Sec. 9 metrics.

For every logs/s1/<controller>.ulg:
  - window = schedule activation .. activation + duration (from the wrench CSV);
  - |q_e| vs the commanded attitude setpoint, |Omega~| (= |Omega - Re^T Omega_d|, with
    Omega_d from the controller status when available, else 0), tau [N m],
    position excursion |p - p_ref| (p_ref = hover position at activation);
  - recovery time after each pulse pair: time until |q_e| < 0.02 (~2.3 deg) and stays;
  - metrics -> analysis/out/s1_metrics.json, s1_table.tex, resampled signals -> s1_<ctrl>.npz

Usage: python3 analysis/analyze_s1.py [--scenario s1|s4] [--controllers lipschitz native pd ftsmc]
"""
import argparse, json, sys
from pathlib import Path

import numpy as np
import yaml

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ulog_tools import Log, quat_error, interp_quat, interp_rows, rotmat, load_wrench_csv, ROOT
from metrics_common import attitude_metrics, torque_metrics, position_metrics, settling_time, latex_table

OUT = ROOT / "analysis" / "out"


def pulse_groups(sched, gap=1.0):
    """Group pulses closer than `gap` s (the opposite-sign pairs and the final train)."""
    starts = sorted(p["start"] for p in sched["pulses"])
    groups, cur = [], [starts[0]]
    for s in starts[1:]:
        if s - cur[-1] < gap:
            cur.append(s)
        else:
            groups.append(cur); cur = [s]
    groups.append(cur)
    ends = []
    for g in groups:
        last = [p for p in sched["pulses"] if p["start"] == g[-1]][0]
        ends.append(last["start"] + last["duration"])
    return [(g[0], e) for g, e in zip(groups, ends)]


def analyze(ctrl, sched, scenario="s1"):
    ulg = ROOT / "logs" / scenario / f"{ctrl}.ulg"
    L = Log(ulg)
    tw, W = load_wrench_csv(ROOT / "logs" / scenario / f"{ctrl}_wrench.csv")
    if len(tw) == 0:  # no applied wrench (wind run): window starts at the schedule activation time of the run json
        info = json.load(open(ROOT / "logs" / scenario / f"{ctrl}_run.json"))
        if "error" in info:
            raise RuntimeError(f"failed run: {info['error']}")
        tw = np.array([info["t_sim_schedule_approx"]]); W = np.zeros((1, 3))
    t_on = tw[0]
    T = float(sched.get("duration", 20.0))
    t_off = t_on + T
    # base time: gyro samples
    tg, w = L.rates()
    m = (tg >= t_on) & (tg <= t_off)
    t = tg[m]; w = w[m]
    ta, q = L.attitude(); Q = interp_quat(ta, q, t)
    ts, qsp = L.att_setpoint(); Qd = interp_quat(ts, qsp, t)
    Qe = quat_error(Q, Qd); qv = np.linalg.norm(Qe[:, 1:], axis=1)
    # Omega~ with Omega_d from the status (external) or zero (native: setpoint ~ constant in hover)
    if L.has("quat_att_control_status"):
        st = L.status(); wd = interp_rows(st["t"], np.column_stack([st[f"omega_d[{i}]"] for i in range(3)]), t)
    else:
        wd = np.zeros_like(w)
    Re = rotmat(Qe); wt = w - np.einsum("nji,nj->ni", Re, wd)  # Re^T Omega_d
    wn = np.linalg.norm(wt, axis=1)
    tt, tau = L.torque_nm(); mt = (tt >= t_on) & (tt <= t_off); tt = tt[mt]; tau = tau[mt]
    tp, p = L.position(); P = interp_rows(tp, p, t); p_ref = P[0]
    sat = 0.0
    if L.has("quat_att_control_status"):
        ms = (st["t"] >= t_on) & (st["t"] <= t_off); sat = 100.0 * st["saturated"][ms].mean()
    res = attitude_metrics(t, qv, wn, t_ref=t_on, qv_tol=0.02)
    res.update(torque_metrics(tt, tau))
    res.update(position_metrics(t, P, p_ref))
    res["sat_frac"] = float(sat)
    # recovery after each pulse group: first time after the group's end at which |q_e| is back
    # within 0.01 (~1.1 deg) of its pre-pulse quasi-steady value and stays there (the proposed law
    # has no integrator, so the constant bias leaves a residual |q_e| ~ |bias|/k3 that is not a
    # "recovery" quantity)
    rec = []
    groups = pulse_groups(sched) if sched.get("pulses") else []
    if "payload" in sched:  # S4: the attach and detach steps
        pl = sched["payload"]; groups = [(pl["attach"], pl["attach"]), (pl["detach"], pl["detach"])]
    for (g0, g1) in groups:
        pre = (t >= t_on + g0 - 0.6) & (t <= t_on + g0 - 0.1)
        base = float(np.median(qv[pre])) if pre.any() else 0.0
        a = t_on + g1
        b = a + 2.5  # look-ahead; next group is >= 3 s later
        mm = (t >= a) & (t <= b)
        rec.append(settling_time(t[mm] - a, np.abs(qv[mm] - base), 0.01))
    res["recovery_s"] = rec
    res["recovery_mean"] = float(np.nanmean(rec)) if rec else float("nan"); res["recovery_max"] = float(np.nanmax(rec)) if rec else float("nan")
    if "payload" in sched:  # S4: steady-state attitude error while the payload is attached (last 3 s before detach)
        pl = sched["payload"]; mss = (t >= t_on + pl["detach"] - 3.0) & (t <= t_on + pl["detach"] - 0.2)
        res["qv_ss"] = float(np.median(qv[mss])); res["qv_ss_deg"] = float(np.degrees(2 * np.arcsin(res["qv_ss"])))
    res["qv_peak_deg"] = float(np.degrees(2 * np.arcsin(min(1.0, qv.max()))))
    res["rate_hz"] = float((len(t) - 1) / (t[-1] - t[0]))
    res["t_on"] = float(t_on)
    np.savez(OUT / f"{scenario}_{ctrl}.npz", t=t - t_on, qv=qv, wn=wn, t_tau=tt - t_on, tau=tau, pos_err=np.linalg.norm(P - p_ref, axis=1),
             t_w=tw - t_on, W=W, Qe=Qe, wt=wt)
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--controllers", nargs="+", default=["lipschitz", "native", "pd", "ftsmc"])
    ap.add_argument("--scenario", default="s1", choices=["s1", "s4", "s1_wind"])
    ap.add_argument("--schedule", default=None)
    a = ap.parse_args()
    if a.schedule is None:
        a.schedule = str(ROOT / {"s1": "scenarios/disturbance.yaml", "s4": "scenarios/payload.yaml", "s1_wind": "scenarios/wind.yaml"}[a.scenario])
    OUT.mkdir(parents=True, exist_ok=True)
    sched = yaml.safe_load(open(a.schedule))
    rows = {}
    for c in a.controllers:
        if not (ROOT / "logs" / a.scenario / f"{c}.ulg").exists():
            print("missing", c); continue
        rows[c] = analyze(c, sched, a.scenario)
        r = rows[c]
        print(f"{c:10s} peak|qe| {r['qv_peak']:.4f} ({r['qv_peak_deg']:.1f} deg)  L1 {r['qv_L1']:.4f}  rec mean/max {r['recovery_mean']:.2f}/{r['recovery_max']:.2f} s  "
              f"tau_max {r['tau_max']:.3f}  TV {r['TV_tau']:.1f}  taudot_max {r['taudot_max']:.0f}  pos rmse/max {r['pos_rmse']:.3f}/{r['pos_max']:.3f} m  sat {r['sat_frac']:.1f}%  rate {r['rate_hz']:.0f} Hz")
    json.dump(rows, open(OUT / f"{a.scenario}_metrics.json", "w"), indent=2)
    metrics = ["qv_peak", "qv_L1", "qv_L2sq", "ITAE", "recovery_mean", "recovery_max", "w_max", "w_L2sq", "qv_final",
               "tau_max", "tau_L1", "tau_L2sq", "TV_tau", "taudot_max", "pos_rmse", "pos_max", "sat_frac"]
    rate = np.mean([r["rate_hz"] for r in rows.values()]) if rows else 0
    if a.scenario == "s1_wind":
        metrics = ["qv_peak", "qv_L1", "qv_L2sq", "w_max", "w_L2sq", "tau_max", "tau_L1", "tau_L2sq", "TV_tau", "taudot_max", "pos_rmse", "pos_max", "sat_frac"]
        tex = latex_table(rows, metrics, "Wind run: hover in the Gazebo WindEffects world (mean 5.4 m/s with gusts), 20 s window, x500 SITL (non-deterministic, one run per controller).",
                          "tab:s1_wind", f"Log/control rate {rate:.0f} Hz.")
    elif a.scenario == "s1":
        tex = latex_table(rows, metrics, "S1: hover under the torque-disturbance schedule (20 s window), x500 SITL.",
                          "tab:s1", f"Log/control rate {rate:.0f} Hz. Recovery: time after each pulse group until $\\|q_e\\|$ is back within 0.01 of its pre-pulse value. "
                          "Saturation: fraction of samples with the component-wise torque limit active.")
    else:
        from metrics_common import METRIC_LABELS
        METRIC_LABELS["qv_ss"] = (r"$\|q_e\|$ steady (payload on)", "{:.4f}", "min")
        metrics = ["qv_peak", "qv_ss", "qv_L1", "ITAE", "recovery_mean", "recovery_max", "w_max", "tau_max", "tau_L1", "TV_tau", "taudot_max", "pos_rmse", "pos_max", "sat_frac"]
        tex = latex_table(rows, metrics, "S4: 100 g payload 10 cm off-centre attached at 3 s and detached at 13 s during hover, x500 SITL.",
                          "tab:s4", f"Log/control rate {rate:.0f} Hz. Recovery: time after attach/detach until $\\|q_e\\|$ is back within 0.01 of its pre-step value.")
    open(OUT / f"{a.scenario}_table.tex", "w").write(tex)
    print("wrote", OUT / f"{a.scenario}_metrics.json", OUT / f"{a.scenario}_table.tex")


if __name__ == "__main__":
    main()
