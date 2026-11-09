#!/usr/bin/env python3
"""Normalized torque -> physical torque mapping of the PX4 control allocator
for the gz x500 (airframe 4001), replicating ControlAllocationPseudoInverse
(geninv + updateControlAllocationMatrixScale + normalizeControlAllocationMatrix)
and the Gazebo MulticopterMotorModel.

Prints the effectiveness matrix B, the normalized mixer M, the motor deltas per
unit normalized torque and the resulting N m per unit normalized torque,
linearised at hover.  Verified against the SITL static test (see report.md).

Usage: python3 analysis/allocator_map.py [--json out.json]
"""
import argparse, json
import numpy as np

# PX4 airframe 4001_gz_x500 (CA_* defaults): position [m], KM, CT default 6.5
ROTORS = [  # px, py, km
    ( 0.13,  0.22,  0.05),
    (-0.13, -0.20,  0.05),
    ( 0.13, -0.22, -0.05),
    (-0.13,  0.20, -0.05),
]
CT = 6.5
# gz x500 model.sdf: rotor positions converted from the SDF FLU frame to PX4 FRD (x fwd, y right, z down)
#   rotor_0 (0.174,-0.174) FLU -> front-right, rotor_1 back-left, rotor_2 front-left, rotor_3 back-right
GZ_POS = [(0.174, 0.174), (-0.174, -0.174), (0.174, -0.174), (-0.174, 0.174)]
GZ_DIR = [+1, +1, -1, -1]           # +1 = CCW seen from above; a CCW rotor applies +yaw (FRD) reaction torque
MOTOR_CONSTANT = 8.54858e-6         # N / (rad/s)^2
MOMENT_CONSTANT = 0.016             # N m per N of thrust
MAX_ROT_VEL = 1000.0                # rad/s
EC_MIN, EC_MAX = 150.0, 1000.0      # SIM_GZ_EC_MIN/MAX -> motor speed command [rad/s]
MASS = 2.0; G = 9.81


def px4_effectiveness():
    B = np.zeros((6, 4))
    axis = np.array([0.0, 0.0, -1.0])
    for i, (px, py, km) in enumerate(ROTORS):
        pos = np.array([px, py, 0.0])
        thrust = CT * axis
        moment = CT * np.cross(pos, axis) - CT * km * axis
        B[0:3, i] = moment
        B[3:6, i] = thrust
    return B


def px4_mixer(B):
    """geninv then the multirotor normalisation (normalize_rpy = true)."""
    M = np.linalg.pinv(B)          # 4 x 6, columns: roll pitch yaw tx ty tz
    n_roll = np.sum(np.abs(M[:, 0]) > 1e-3)
    n_pitch = np.sum(np.abs(M[:, 1]) > 1e-3)
    roll_scale = np.sqrt(np.sum(M[:, 0] ** 2) / (n_roll / 2.0)) if n_roll else 1.0
    pitch_scale = np.sqrt(np.sum(M[:, 1] ** 2) / (n_pitch / 2.0)) if n_pitch else 1.0
    scale = np.ones(6)
    scale[0] = scale[1] = max(roll_scale, pitch_scale)
    scale[2] = M[:, 2].max()
    for ax in (2, 1, 0):
        col = np.abs(M[:, 3 + ax]); nz = col > np.finfo(np.float32).eps
        scale[3 + ax] = col.sum() / nz.sum() if nz.sum() else scale[5]
    Mn = M / scale
    Mn[np.abs(Mn) < 1e-3] = 0.0
    return M, Mn, scale


def gz_torque_from_u(u):
    """Physical body torque [N m] and total thrust [N] for motor commands u in [0,1]."""
    w = EC_MIN + u * (EC_MAX - EC_MIN)
    T = MOTOR_CONSTANT * w ** 2
    tau = np.zeros(3); thrust = 0.0
    for i, (px, py) in enumerate(GZ_POS):
        # r x F with F = (0, 0, -T) in FRD: (-y T, x T, 0)
        tau[0] += -py * T[i]
        tau[1] += px * T[i]
        tau[2] += GZ_DIR[i] * MOMENT_CONSTANT * T[i]
        thrust += T[i]
    return tau, thrust


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--json"); a = ap.parse_args()
    B = px4_effectiveness(); M, Mn, scale = px4_mixer(B)
    np.set_printoptions(precision=4, suppress=True)
    print("PX4 effectiveness B (rows roll,pitch,yaw,tx,ty,tz; cols motor0..3):\n", B)
    print("pseudo-inverse pinv(B) (rows motor0..3):\n", M)
    print("normalisation scale (roll,pitch,yaw,tx,ty,tz):", scale)
    print("normalised mixer M_n = pinv(B)/scale:\n", Mn)
    # hover: u such that total thrust = m g
    T_h = MASS * G / 4; w_h = np.sqrt(T_h / MOTOR_CONSTANT); u_h = (w_h - EC_MIN) / (EC_MAX - EC_MIN)
    print(f"\nhover: T/motor = {T_h:.3f} N, omega = {w_h:.1f} rad/s, u = {u_h:.4f}  (max thrust/motor {MOTOR_CONSTANT*MAX_ROT_VEL**2:.2f} N)")
    dT_du = 2 * MOTOR_CONSTANT * w_h * (EC_MAX - EC_MIN)
    print(f"dT/du at hover = {dT_du:.3f} N per unit u")
    out = {"u_hover": u_h, "dT_du_hover": dT_du, "scale": scale.tolist(), "mixer_normalized": Mn.tolist()}
    names = ["roll", "pitch", "yaw"]
    for ax in range(3):
        du = Mn[:, ax]                               # motor delta per unit normalised torque
        tau0, _ = gz_torque_from_u(np.full(4, u_h))
        # finite-difference linearisation at hover with a small normalised step
        eps = 0.01
        tau1, _ = gz_torque_from_u(np.full(4, u_h) + eps * du)
        gain = (tau1 - tau0)[ax] / eps
        # also the exact value at the normalised torque that saturates a motor
        tau_sat_norm = min((1 - u_h) / abs(d) if d > 0 else u_h / abs(d) for d in du if abs(d) > 0)
        print(f"{names[ax]:5s}: du per unit = {du}  ->  {gain:.4f} N m per unit normalised torque"
              f"  (motor saturates at |tau_norm| = {tau_sat_norm:.3f} -> ~{gain*tau_sat_norm:.3f} N m at hover)")
        out[f"Nm_per_unit_{names[ax]}"] = gain
        out[f"sat_norm_{names[ax]}"] = tau_sat_norm
    if a.json:
        json.dump(out, open(a.json, "w"), indent=2); print("wrote", a.json)


if __name__ == "__main__":
    main()
