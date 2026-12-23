#!/usr/bin/env python3
"""Parameters of the quaternion attitude controllers for your own multirotor.

The control law works in N m, PX4 works with a normalized torque. The conversion
(MC_QA_TRQ_R/P/Y) depends on the vehicle, and so do the inertia, the torque limits and the
gains. This script computes them from a short YAML description and writes a parameter file
for QGroundControl (Vehicle Setup > Parameters > Tools > Load from file).

It reproduces the PX4 pseudo-inverse allocator (geninv + per-axis normalization) and
linearizes the motors at hover. Gains are those of the paper scaled with the roll inertia,
which keeps the closed-loop time constants of the x500 simulated in the paper.

Usage: python3 analysis/vehicle_params.py hardware/my_vehicle.yaml [-o my_vehicle.params]
       python3 analysis/vehicle_params.py hardware/x500_sitl.yaml      # check: SITL defaults
"""
import argparse, math, sys
from pathlib import Path

import numpy as np
import yaml

G = 9.81
# gains and inertia of the x500 used in the paper (scenarios/gains.yaml)
REF = dict(Jxx=0.021667, k1=0.05, k3=2.0, k4=0.35, kappa=0.3, b=0.05, tau_max=1.3)


def mixer(rotors, ct=6.5):
    """Normalized PX4 mixer (n x 3: roll, pitch, yaw). rotors: rows px, py, km (km > 0: CCW), as CA_ROTORi_*."""
    B = np.zeros((6, len(rotors))); axis = np.array([0.0, 0.0, -1.0])
    for i, (px, py, km) in enumerate(rotors):
        B[:3, i] = ct * np.cross([px, py, 0.0], axis) - ct * km * axis
        B[3:, i] = ct * axis
    if np.linalg.matrix_rank(B) < 4:
        sys.exit("the rotor geometry cannot produce independent roll, pitch, yaw and thrust")
    M = np.linalg.pinv(B)[:, :3]
    rp = max(np.sqrt((M[:, k] ** 2).sum() / ((np.abs(M[:, k]) > 1e-3).sum() / 2)) for k in (0, 1))
    M = M / np.array([rp, rp, M[:, 2].max()])
    M[np.abs(M) < 1e-3] = 0.0
    return M


def thrust(u, v):
    """Thrust of one motor [N] for the allocator output u in [0, 1]."""
    f = float(v.get("thr_mdl_fac", 0.0))      # THR_MDL_FAC: PX4 inverts rel_thrust = f s^2 + (1 - f) s
    s = u if f <= 0 else (-(1 - f) + np.sqrt((1 - f) ** 2 + 4 * f * u)) / (2 * f)
    c0 = float(v.get("idle", 0.0)); s = c0 + (1 - c0) * s
    a = float(v.get("thrust_curve", 1.0))     # real motor: T / T_max = a s^2 + (1 - a) s
    return float(v["max_thrust_per_motor"]) * (a * s ** 2 + (1 - a) * s)


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("vehicle"); ap.add_argument("-o", "--output")
    a = ap.parse_args()
    v = yaml.safe_load(open(a.vehicle))
    J = [float(x) for x in v["inertia"]]
    ca = [[float(x) for x in r] for r in v["rotors"]]
    real = [[float(x) for x in r] for r in v.get("rotors_real", v["rotors"])]
    n = len(ca); M = mixer(ca)
    if len(real) != n:
        sys.exit("rotors and rotors_real must have the same length")

    target = float(v["mass"]) * G / n
    if target >= thrust(1.0, v):
        sys.exit("the motors cannot lift this mass: check mass and max_thrust_per_motor")
    lo, hi = 0.0, 1.0
    for _ in range(60):
        mid = 0.5 * (lo + hi); lo, hi = (mid, hi) if thrust(mid, v) < target else (lo, mid)
    u_h = 0.5 * (lo + hi)
    slope = (thrust(u_h + 1e-4, v) - thrust(u_h - 1e-4, v)) / 2e-4

    # physical torque per unit thrust of each rotor (FRD): roll -y, pitch x, yaw km
    arm = np.array([[-py, px, km] for px, py, km in real])
    trq = [slope * float(M[:, k] @ arm[:, k]) for k in range(3)]
    room = [min((1 - u_h) / abs(m) if m * s > 0 else u_h / abs(m) for m in M[:, k] if abs(m) > 0 for s in (1, -1)) for k in range(3)]
    budget = [trq[k] * room[k] for k in range(3)]
    if min(trq) <= 0:
        sys.exit("negative torque gain: check the rotor order, positions and the sign of km")

    s = J[0] / REF["Jxx"]
    k3, k4 = REF["k3"] * s, REF["k4"] * s
    tau_max = min(REF["tau_max"] * s, 0.6 * min(budget[:2]))
    p = dict(MC_ATT_CTRL_SEL=0, MC_QA_JXX=J[0], MC_QA_JYY=J[1], MC_QA_JZZ=J[2],
             MC_QA_TRQ_R=trq[0], MC_QA_TRQ_P=trq[1], MC_QA_TRQ_Y=trq[2], MC_QA_TAU_MAX_Y=budget[2],
             MC_QA_FF_MODE=0, MC_QA_REF_MODE=0,
             MC_QL_K1=REF["k1"] * s, MC_QL_K3=k3, MC_QL_K4=k4, MC_QL_KAPPA=REF["kappa"] * s, MC_QL_B=REF["b"],
             MC_QL_TAU_MAX=tau_max)

    print(f"{v.get('name', a.vehicle)}: {n} rotors, hover command {u_h:.3f}, thrust-to-weight {thrust(1.0, v) / target:.2f}")
    print(f"{'axis':6s}{'N m per unit':>14s}{'saturates at [N m]':>20s}")
    for k, name in enumerate(("roll", "pitch", "yaw")):
        print(f"{name:6s}{trq[k]:14.4f}{budget[k]:20.3f}")
    wn = math.sqrt(k3 / (2 * J[0]))
    print(f"small-angle roll loop: wn = {wn:.1f} rad/s, damping ratio = {k4 / (2 * J[0] * wn):.2f}")
    if u_h > 0.75:
        print("WARNING: hover command above 0.75, little torque margin")
    if not (0.33 < J[1] / J[0] < 3):
        print("WARNING: roll and pitch inertia are very different; the gains are common to all axes")
    if tau_max < REF["tau_max"] * s:
        print("note: MC_QL_TAU_MAX limited to 60 % of the available torque")
    print()
    for k, x in p.items():
        print(f"  {k:16s} {x if isinstance(x, int) else round(x, 5)}")
    if a.output:
        with open(a.output, "w") as f:
            f.write("# Quaternion attitude controllers, generated by analysis/vehicle_params.py\n"
                    "# Vehicle-Id Component-Id Name Value Type\n")
            for k, x in p.items():
                f.write(f"1\t1\t{k}\t{x if isinstance(x, int) else format(x, '.6f')}\t{6 if isinstance(x, int) else 9}\n")
        print("\nwrote", Path(a.output))


if __name__ == "__main__":
    main()
