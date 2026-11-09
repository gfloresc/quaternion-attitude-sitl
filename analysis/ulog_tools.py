"""ULog -> numpy helpers shared by the analysis scripts.

Conventions: times in seconds (PX4 hrt = Gazebo sim time in SITL lockstep),
quaternions scalar-first, body frame FRD, torques in N m from
quat_att_control_status (external controllers) or reconstructed from the
normalized vehicle_torque_setpoint with the allocator mapping (native).
"""
from __future__ import annotations

import json
from pathlib import Path

import numpy as np
import yaml
from pyulog import ULog

ROOT = Path(__file__).resolve().parents[1]
TOPICS = ["vehicle_attitude", "vehicle_angular_velocity", "vehicle_attitude_setpoint",
          "vehicle_rates_setpoint", "vehicle_torque_setpoint", "vehicle_thrust_setpoint",
          "vehicle_local_position", "vehicle_local_position_setpoint", "quat_att_control_status",
          "actuator_motors", "esc_status", "control_allocator_status", "vehicle_land_detected"]

_GAINS = yaml.safe_load(open(ROOT / "scenarios" / "gains.yaml"))
TRQ_SCALE = np.array([_GAINS["common"]["MC_QA_TRQ_R"], _GAINS["common"]["MC_QA_TRQ_P"],
                      _GAINS["common"]["MC_QA_TRQ_Y"]])
J_X500 = np.diag([_GAINS["common"]["MC_QA_JXX"], _GAINS["common"]["MC_QA_JYY"], _GAINS["common"]["MC_QA_JZZ"]])


class Log:
    def __init__(self, path: str | Path):
        self.path = Path(path)
        self.u = ULog(str(self.path), message_name_filter_list=TOPICS)
        self._d = {}
        for d in self.u.data_list:
            self._d.setdefault(d.name, {})[d.multi_id] = d.data

    def has(self, name: str) -> bool:
        return name in self._d

    def t(self, name: str, inst: int = 0, field: str = "timestamp") -> np.ndarray:
        d = self._d[name][inst]
        f = "timestamp_sample" if (field == "timestamp_sample" and "timestamp_sample" in d) else "timestamp"
        return d[f] * 1e-6

    def f(self, name: str, field: str, inst: int = 0) -> np.ndarray:
        return self._d[name][inst][field]

    def vec(self, name: str, base: str, n: int = 3, inst: int = 0, start: int = 0) -> np.ndarray:
        return np.column_stack([self.f(name, f"{base}[{i}]", inst) for i in range(start, start + n)])

    # ── derived signals ──
    def attitude(self):
        """t, q (N x 4, scalar first)"""
        return self.t("vehicle_attitude", field="timestamp_sample"), self.vec("vehicle_attitude", "q", 4)

    def rates(self):
        return self.t("vehicle_angular_velocity", field="timestamp_sample"), self.vec("vehicle_angular_velocity", "xyz")

    def att_setpoint(self):
        return self.t("vehicle_attitude_setpoint"), self.vec("vehicle_attitude_setpoint", "q_d", 4)

    def torque_norm(self):
        return self.t("vehicle_torque_setpoint", field="timestamp_sample"), self.vec("vehicle_torque_setpoint", "xyz")

    def torque_nm(self):
        """Physical torque [N m]: controller status when available, else normalized x mapping."""
        if self.has("quat_att_control_status"):
            d = self._d["quat_att_control_status"][0]
            act = d["active"].astype(bool)
            if act.any():
                t = d["timestamp_sample"][act] * 1e-6
                return t, np.column_stack([d[f"torque_nm[{i}]"][act] for i in range(3)])
        t, tn = self.torque_norm()
        return t, tn * TRQ_SCALE

    def status(self):
        d = self._d["quat_att_control_status"][0]
        act = d["active"].astype(bool)
        out = {k: (d[k][act] if d[k].ndim else d[k]) for k in d.keys()}
        out["t"] = d["timestamp_sample"][act] * 1e-6
        return out

    def position(self):
        d = self._d["vehicle_local_position"][0]
        return d["timestamp"] * 1e-6, np.column_stack([d["x"], d["y"], d["z"]])

    def position_setpoint(self):
        d = self._d["vehicle_local_position_setpoint"][0]
        return d["timestamp"] * 1e-6, np.column_stack([d["x"], d["y"], d["z"]])


# ── quaternion helpers (scalar first) ──
def qmul(a, b):
    a = np.asarray(a); b = np.asarray(b)
    w = a[..., 0] * b[..., 0] - np.sum(a[..., 1:] * b[..., 1:], axis=-1)
    v = (a[..., :1] * b[..., 1:] + b[..., :1] * a[..., 1:] + np.cross(a[..., 1:], b[..., 1:]))
    return np.concatenate([w[..., None], v], axis=-1)


def qinv(q):
    q = np.asarray(q)
    return np.concatenate([q[..., :1], -q[..., 1:]], axis=-1)


def qnorm(q):
    return q / np.linalg.norm(q, axis=-1, keepdims=True)


def rotmat(q):
    """R(Q) = I + 2 q0 [q]x + 2 [q]x^2 for arrays (N,4) -> (N,3,3)"""
    q = np.asarray(q)
    q0, v = q[..., 0], q[..., 1:]
    N = q.shape[0]
    K = np.zeros((N, 3, 3))
    K[:, 0, 1] = -v[:, 2]; K[:, 0, 2] = v[:, 1]
    K[:, 1, 0] = v[:, 2]; K[:, 1, 2] = -v[:, 0]
    K[:, 2, 0] = -v[:, 1]; K[:, 2, 1] = v[:, 0]
    return np.eye(3)[None] + 2 * q0[:, None, None] * K + 2 * K @ K


def quat_error(q, qd):
    """Q_e = Q_d^-1 * Q with q0e >= 0 (SPEC Sec. 1)."""
    qe = qnorm(qmul(qinv(qd), q))
    s = np.where(qe[:, 0] < 0, -1.0, 1.0)
    return qe * s[:, None]


def interp_rows(t_src, X, t_dst):
    X = np.asarray(X)
    if X.ndim == 1:
        return np.interp(t_dst, t_src, X)
    return np.column_stack([np.interp(t_dst, t_src, X[:, i]) for i in range(X.shape[1])])


def interp_quat(t_src, Q, t_dst):
    """Component-wise interpolation + renormalisation (fine for dense data); sign-continuity enforced."""
    Q = np.array(Q, copy=True)
    for i in range(1, len(Q)):
        if np.dot(Q[i], Q[i - 1]) < 0:
            Q[i] = -Q[i]
    return qnorm(interp_rows(t_src, Q, t_dst))


def principal_angle(qe):
    return 2 * np.arccos(np.clip(np.abs(qe[:, 0]), 0, 1))


def load_wrench_csv(path):
    w = np.loadtxt(path, delimiter=",", skiprows=1, ndmin=2)
    if w.size == 0:
        return np.zeros(0), np.zeros((0, 3))
    return w[:, 0], w[:, 1:4]


def load_run_json(path):
    return json.load(open(path))
