"""Metrics and Lyapunov helpers for the attitude simulations."""
from __future__ import annotations

import numpy as np
from controller_torres import Rq, TorresConfig


def V_cross(q0e: float, qe: np.ndarray, Ot: np.ndarray, cfg: TorresConfig) -> float:
    """V = 2*k3*(1-q0e) + 1/2*Ot'J*Ot + b*qe'J*Ot."""
    return 2 * cfg.k3 * (1 - q0e) + 0.5 * Ot @ (cfg.J @ Ot) + cfg.b * qe @ (cfg.J @ Ot)


def torque_norm(tau: np.ndarray) -> np.ndarray:
    return np.linalg.norm(tau, axis=1)


def quat_vec_norm(Qarr: np.ndarray) -> np.ndarray:
    return np.linalg.norm(Qarr[:, 1:], axis=1)


def omega_norm(Oarr: np.ndarray) -> np.ndarray:
    return np.linalg.norm(Oarr, axis=1)


def rotation_trace_from_quat(Qarr: np.ndarray) -> np.ndarray:
    return np.array([np.trace(Rq(Q / np.linalg.norm(Q))) for Q in Qarr])


def principal_angle_from_quat(Qarr: np.ndarray) -> np.ndarray:
    traces = rotation_trace_from_quat(Qarr)
    c = np.clip((traces - 1.0) / 2.0, -1.0, 1.0)
    return np.arccos(c)


def control_effort_metrics(t: np.ndarray, tau: np.ndarray) -> dict:
    tau_n = torque_norm(tau)
    return {
        "peak_norm": float(np.max(tau_n)),
        "l1_norm": float(np.trapezoid(tau_n, t)),
        "l2_sq": float(np.trapezoid(tau_n**2, t)),
        "peak_components": np.max(np.abs(tau), axis=0),
    }

def control_metrics(t, tau):
    """
    Control effort + smoothness/chattering-related metrics.
    """
    t = np.asarray(t).reshape(-1)
    tau = np.asarray(tau)

    tau_norm = np.linalg.norm(tau, axis=1)

    dt = np.diff(t)
    dtau = np.diff(tau, axis=0)
    dtau_norm = np.linalg.norm(dtau, axis=1)

    dt_safe = np.where(dt > 0, dt, 1.0)
    tau_dot = dtau / dt_safe[:, None]
    tau_dot_norm = np.linalg.norm(tau_dot, axis=1)

    out = {
        "peak_tau": float(np.max(tau_norm)),
        "L1_tau": float(np.trapezoid(tau_norm, t)),
        "L2_tau": float(np.trapezoid(tau_norm**2, t)),
        "TV_tau": float(np.sum(dtau_norm)),
        "peak_dtau": float(np.max(tau_dot_norm)) if len(tau_dot_norm) > 0 else 0.0,
        "L1_dtau": float(np.sum(dtau_norm)),
        "L2_dtau": float(np.trapezoid(tau_dot_norm**2, t[:-1])) if len(tau_dot_norm) > 0 else 0.0,
    }

    for i in range(tau.shape[1]):
        out[f"peak_tau{i+1}"] = float(np.max(np.abs(tau[:, i])))
        out[f"TV_tau{i+1}"] = float(np.sum(np.abs(np.diff(tau[:, i]))))
        if tau.shape[0] > 1:
            taui_dot = np.diff(tau[:, i]) / dt_safe
            out[f"peak_dtau{i+1}"] = float(np.max(np.abs(taui_dot)))
        else:
            out[f"peak_dtau{i+1}"] = 0.0

    return out


import numpy as np


def vecnorm(X):
    X = np.asarray(X)
    return np.linalg.norm(X, axis=1)


def settling_time(t, y, tol, hold_last=True):
    """
    Settling time for a nonnegative signal y(t):
    first time after which y stays below tol.
    If not settled, returns np.nan.
    """
    t = np.asarray(t).reshape(-1)
    y = np.asarray(y).reshape(-1)

    if len(t) != len(y):
        raise ValueError("t and y must have the same length")

    for k in range(len(y)):
        if np.all(y[k:] <= tol):
            return float(t[k])

    return np.nan


def regulation_metrics(t, Qh, Oh, tau, qv_tol=0.02, O_tol=0.05,
                       w_O=0.1, w_tau=0.01, eps=1e-12):
    """
    Performance metrics for regulation:
      - attitude error metrics based on ||q_v||
      - angular velocity metrics based on ||Omega||
      - settling times
      - weighted trade-off cost
      - extra efficiency metrics:
          * ISE
          * energy-normalized error
          * control efficiency index
    """
    t = np.asarray(t).reshape(-1)
    Qh = np.asarray(Qh)
    Oh = np.asarray(Oh)
    tau = np.asarray(tau)

    qv_norm = vecnorm(Qh[:, 1:])
    O_norm = vecnorm(Oh)
    tau_norm = vecnorm(tau)

    out = {}

    # -----------------------------
    # Base error metrics
    # -----------------------------
    out["peak_qv"] = float(np.max(qv_norm))
    out["L1_qv"]   = float(np.trapezoid(qv_norm, t))
    out["L2_qv"]   = float(np.trapezoid(qv_norm**2, t))
    out["ITAE_qv"] = float(np.trapezoid(t * qv_norm, t))

    out["peak_O"] = float(np.max(O_norm))
    out["L1_O"]   = float(np.trapezoid(O_norm, t))
    out["L2_O"]   = float(np.trapezoid(O_norm**2, t))

    out["qv_final"] = float(qv_norm[-1])
    out["O_final"]  = float(O_norm[-1])

    out["ts_qv"] = settling_time(t, qv_norm, qv_tol)
    out["ts_O"]  = settling_time(t, O_norm, O_tol)

    out["J_tradeoff"] = float(
        np.trapezoid(qv_norm**2 + w_O * O_norm**2 + w_tau * tau_norm**2, t)
    )

    # -----------------------------
    # New metrics
    # -----------------------------
    # ISE
    out["ISE_qv"] = float(np.trapezoid(qv_norm**2, t))
    out["ISE_O"]  = float(np.trapezoid(O_norm**2, t))

    # Control energy
    out["E_tau"] = float(np.trapezoid(tau_norm**2, t))

    # Energy-normalized error (lower is better)
    out["ENE_qv"] = float(out["ISE_qv"] / (out["E_tau"] + eps))
    out["ENE_O"]  = float(out["ISE_O"]  / (out["E_tau"] + eps))

    # Control efficiency index (higher is better)
    out["CEI_qv"] = float(1.0 / (out["ISE_qv"] * out["E_tau"] + eps))
    out["CEI_O"]  = float(1.0 / (out["ISE_O"]  * out["E_tau"] + eps))

    return out


def print_metrics(title, metrics_dict, metric_order):
    print(f"\n{title}:")
    for k in metric_order:
        if k in metrics_dict:
            v = metrics_dict[k]
            if isinstance(v, float) and np.isnan(v):
                print(f"{k:15s}: nan")
            else:
                print(f"{k:15s}: {v:.6f}")