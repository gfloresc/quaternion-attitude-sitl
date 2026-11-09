#!/usr/bin/env python3
"""SITL check of the allocator mapping (SPEC Sec. 6, report Sec. 3.1), from a flight log:

1. mixer: least-squares fit of actuator_motors.control[i] on (torque_norm, thrust) ->
   compare with the normalised mixer of analysis/allocator_map.py;
2. motor model: esc_status rpm (gz motor speed command, rad/s) vs 150 + 850 u;
3. end-to-end torque: J*omega_dot + omega x J omega (from vehicle_angular_velocity.xyz
   with its derivative) regressed on the commanded torque [N m] of the controller status
   during the disturbance window: slope ~1 means the N m -> normalized -> motors -> physics
   chain is consistent (includes motor lag, so the fit uses a 1st-order lag model too).

Usage: python3 analysis/allocator_check.py logs/s1/lipschitz.ulg
"""
import argparse, json, sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from ulog_tools import Log, interp_rows, J_X500, TRQ_SCALE, ROOT
from allocator_map import px4_effectiveness, px4_mixer, EC_MIN, EC_MAX, MOTOR_CONSTANT


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("ulg"); ap.add_argument("--json", default=str(ROOT / "analysis/out/allocator_check.json"))
    a = ap.parse_args()
    L = Log(a.ulg)
    out = {}
    # 1. mixer fit
    tm = L.t("actuator_motors"); U = L.vec("actuator_motors", "control", 4)
    tt, TN = L.torque_norm(); tth = L.t("vehicle_thrust_setpoint"); TH = L.f("vehicle_thrust_setpoint", "xyz[2]")
    m = (tm > tm[0] + 10) & (tm < tm[-1] - 5)
    X = np.column_stack([interp_rows(tt, TN, tm[m]), -interp_rows(tth, TH, tm[m]), np.ones(m.sum())])
    coef, *_ = np.linalg.lstsq(X, U[m], rcond=None)   # 5 x 4: rows roll, pitch, yaw, thrust, offset
    B = px4_effectiveness(); _, Mn, _ = px4_mixer(B)
    fit = coef[:3].T                                   # 4 motors x 3 torque axes
    print("mixer from log (du/d tau_norm, motors x [roll pitch yaw]):\n", np.round(fit, 3))
    print("analytic normalised mixer:\n", np.round(Mn[:, :3], 3))
    print("thrust column from log:", np.round(coef[3], 3), " offset:", np.round(coef[4], 3))
    out["mixer_fit"] = fit.tolist(); out["mixer_analytic"] = Mn[:, :3].tolist(); out["mixer_max_abs_err"] = float(np.abs(fit - Mn[:, :3]).max())
    # 2. motor speed vs u
    if L.has("esc_status"):
        te = L.t("esc_status"); rpm = np.column_stack([L.f("esc_status", f"esc[{i}].esc_rpm") for i in range(4)])
        me = (te > te[0] + 10) & (te < te[-1] - 5)
        Ui = interp_rows(tm, U, te[me])
        ok = Ui.ravel() > 0.05
        A = np.column_stack([Ui.ravel()[ok], np.ones(ok.sum())]); c, *_ = np.linalg.lstsq(A, rpm[me].ravel()[ok], rcond=None)
        print(f"motor speed = {c[0]:.1f} u + {c[1]:.1f} rad/s   (model: {EC_MAX-EC_MIN:.0f} u + {EC_MIN:.0f})")
        out["motor_speed_fit"] = c.tolist()
    # 3. end-to-end torque during the disturbance window (needs the controller status)
    if L.has("quat_att_control_status"):
        st = L.status(); ts = st["t"]; tau_cmd = np.column_stack([st[f"torque_nm[{i}]"] for i in range(3)])
        tw = L.t("vehicle_angular_velocity", field="timestamp_sample"); w = L.vec("vehicle_angular_velocity", "xyz"); wd = L.vec("vehicle_angular_velocity", "xyz_derivative")
        mw = (tw > ts[0] + 5) & (tw < ts[-1] - 5)
        tau_meas = (wd[mw] @ J_X500.T) + np.cross(w[mw], w[mw] @ J_X500.T)
        # subtract the external disturbance torque applied by the gz plugin (S1/S4 logs), if any
        wcsv = Path(a.ulg).with_name(Path(a.ulg).stem + "_wrench.csv")
        if wcsv.exists():
            from ulog_tools import load_wrench_csv
            twr, Wd = load_wrench_csv(wcsv)
            D = interp_rows(twr, Wd, tw[mw]); D[(tw[mw] < twr[0]) | (tw[mw] > twr[-1])] = 0.0
            tau_meas = tau_meas - D
            print(f"subtracted the applied disturbance torque ({wcsv.name})")
        tc = interp_rows(ts, tau_cmd, tw[mw])
        res = {}
        for i, ax in enumerate(["roll", "pitch", "yaw"]):
            # first-order lag fit: tau_meas = g * lag(tau_cmd) ; scan lag time constants
            best = None
            for T in [0.0, 0.01, 0.02, 0.03, 0.05, 0.08, 0.12, 0.16, 0.2]:
                y = tc[:, i].copy()
                if T > 0:
                    dt = np.median(np.diff(tw[mw])); a_ = dt / (T + dt); f = np.zeros_like(y); acc = 0.0
                    for k in range(len(y)):
                        acc += a_ * (y[k] - acc); f[k] = acc
                    y = f
                A = np.column_stack([y, np.ones_like(y)]); c, r, *_ = np.linalg.lstsq(A, tau_meas[:, i], rcond=None)
                rss = float(np.sum((A @ c - tau_meas[:, i]) ** 2))
                if best is None or rss < best[2]:
                    best = (T, c[0], rss, c[1])
            res[ax] = dict(lag_s=best[0], gain=float(best[1]), offset=float(best[3]))
            print(f"{ax}: J*omega_dot + omega x J omega vs commanded torque: gain {best[1]:.3f} (ideal 1) with 1st-order lag {best[0]*1e3:.0f} ms, offset {best[3]:.3f} N m")
        out["end_to_end"] = res
    json.dump(out, open(a.json, "w"), indent=2); print("wrote", a.json)


if __name__ == "__main__":
    main()
