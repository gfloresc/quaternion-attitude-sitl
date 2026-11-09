#!/usr/bin/env python3
"""Quick ULog inspection: topic rates and a summary of the quaternion attitude
controller status (who published vehicle_torque_setpoint when).

Usage: python3 analysis/ulog_inspect.py file.ulg [--topics]
"""
import argparse
import numpy as np
from pyulog import ULog

TOPICS = ["vehicle_attitude", "vehicle_angular_velocity", "vehicle_attitude_setpoint",
          "vehicle_rates_setpoint", "vehicle_torque_setpoint", "vehicle_thrust_setpoint",
          "vehicle_local_position", "quat_att_control_status", "actuator_motors", "esc_status",
          "control_allocator_status"]


def rate(d):
    t = d.data["timestamp"] * 1e-6
    return (len(t) - 1) / (t[-1] - t[0]) if len(t) > 2 and t[-1] > t[0] else float("nan")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("ulg")
    ap.add_argument("--topics", action="store_true", help="list every logged topic")
    a = ap.parse_args()
    u = ULog(a.ulg)
    names = {}
    for d in u.data_list:
        names.setdefault(d.name, []).append(d)
    print(f"{a.ulg}: {len(u.data_list)} topic instances, duration "
          f"{(u.last_timestamp - u.start_timestamp) * 1e-6:.1f} s")
    shown = names.keys() if a.topics else [t for t in TOPICS if t in names]
    for n in shown:
        for d in names[n]:
            print(f"  {n:32s} inst {d.multi_id}  n={len(d.data['timestamp']):7d}  rate={rate(d):7.1f} Hz")
    for n in TOPICS:
        if n not in names:
            print(f"  {n:32s} MISSING")

    if "quat_att_control_status" in names:
        d = names["quat_att_control_status"][0].data
        t = d["timestamp"] * 1e-6
        ctrl = d["controller"]; act = d["active"].astype(bool)
        for c in np.unique(ctrl):
            m = (ctrl == c) & act
            if m.any():
                tau = np.column_stack([d[f"torque_nm[{i}]"][m] for i in range(3)])
                qe = np.column_stack([d[f"q_e[{i}]"][m] for i in range(1, 4)])
                print(f"  controller {c}: active {t[m][0]:.1f}..{t[m][-1]:.1f} s ({m.sum()} samples, "
                      f"{rate_of(t[m]):.1f} Hz), max|tau_i| = {np.abs(tau).max():.3f} N m, "
                      f"max|q_e| = {np.linalg.norm(qe, axis=1).max():.4f}, saturated samples = {d['saturated'][m].sum()}")


def rate_of(t):
    return (len(t) - 1) / (t[-1] - t[0]) if len(t) > 2 else float("nan")


if __name__ == "__main__":
    main()
