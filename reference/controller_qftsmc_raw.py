"""Quaternion fixed-time sliding-mode baseline (QFTSMC).

Regulation-only baseline adapted to the user's simulator and state convention.
State convention here matches controller_torres.py:
    Q = [q0, q1, q2, q3]  (scalar first)
    O = [w1, w2, w3]

The control structure follows the quaternion fixed-time SMC used as the
comparison baseline in Barman & Sinha (2025), specialized to regulation
(R_d = I, w_d = 0), with a small regularization in the discontinuous term to
avoid division by zero numerically.
"""
from __future__ import annotations

from dataclasses import dataclass
import numpy as np

from controller_torres import TorresConfig, qprod, hat, dist


@dataclass
class QFTSMCConfig:
    # Sliding manifold parameters
    alpha1: float = 4.0
    alpha2: float = 1.5
    p: float = 0.6
    q: float = 1.4

    # Reaching law parameters
    beta1: float = 8.0
    beta2: float = 4.0
    p1: float = 0.5
    q1: float = 1.5
    upsilon: float = 8.0


def vecsign(v: np.ndarray) -> np.ndarray:
    n = np.linalg.norm(v)
    if n == 0.0:
        return np.zeros_like(v)
    return v / n


def sig_pow(x: np.ndarray, power: float) -> np.ndarray:
    return np.power(np.abs(x), power) * np.sign(x)


def sliding_q(Q: np.ndarray, O: np.ndarray, qcfg: QFTSMCConfig) -> np.ndarray:
    """Quaternion sliding variable S_q for regulation.

    Paper convention is q_e = [q_re; q_0e]. Here Q = [q0, qv].
    Regulation means q_e = Q up to the same state convention.
    """
    q0e = float(Q[0])
    qre = np.asarray(Q[1:], dtype=float)

    # S_q = e_w + alpha1 * sig(q_re)^p + alpha2 * sig(q_re)^q
    Sq = O + qcfg.alpha1 * sig_pow(qre, qcfg.p) + qcfg.alpha2 * sig_pow(qre, qcfg.q)
    return Sq


def ctrl_reg_qftsmc(Q: np.ndarray, O: np.ndarray, t: float,
                    cfg: TorresConfig, qcfg: QFTSMCConfig) -> tuple[np.ndarray, np.ndarray]:
    q0e = float(Q[0])
    qre = np.asarray(Q[1:], dtype=float)
    Sq = sliding_q(Q, O, qcfg)

    # OJO:
    # esto queda completamente "raw", sin regularización.
    # si qre_i = 0 y p < 1, el término |qre|^(p-1) se vuelve singular.
    # por eso esta versión es solo diagnóstica.
    dvec = qcfg.alpha1 * qcfg.p * np.abs(qre) ** (qcfg.p - 1.0) \
         + qcfg.alpha2 * qcfg.q * np.abs(qre) ** (qcfg.q - 1.0)
    Dq = np.diag(dvec)

    kin_term = (q0e * np.eye(3) + hat(qre)) @ O

    #k_chat = 3.0
    tau = (
        np.cross(O, cfg.J @ O)
        - qcfg.upsilon * vecsign(Sq)
        - 0.5 * cfg.J @ (Dq @ kin_term)
        - qcfg.beta1 * sig_pow(Sq, qcfg.p1)
        - qcfg.beta2 * sig_pow(Sq, qcfg.q1)
        #- k_chat * np.sign(O)
    )
    return tau, Sq


def rhs_reg_qftsmc(t: float, Q: np.ndarray, O: np.ndarray,
                   cfg: TorresConfig, qcfg: QFTSMCConfig, dist_on: bool = True):
    tau, Sq = ctrl_reg_qftsmc(Q, O, t, cfg, qcfg)
    Delta = dist(O, Q[1:], t, cfg, active=dist_on)
    Qdot = 0.5 * qprod(Q, np.array([0.0, O[0], O[1], O[2]]))
    Odot = cfg.Ji @ (-np.cross(O, cfg.J @ O) + tau + Delta)
    return Qdot, Odot


def simulate_qftsmc(Q0: np.ndarray, O0: np.ndarray,
                    cfg: TorresConfig, qcfg: QFTSMCConfig,
                    dist_on: bool = True):
    """
    Euler explícito, sin RK4, para no suavizar la discontinuidad.
    """
    N = int(cfg.T / cfg.dt)
    Qh = np.zeros((N // cfg.stride + 2, 4))
    Oh = np.zeros((N // cfg.stride + 2, 3))
    th = np.zeros(N // cfg.stride + 2)

    Q, O = Q0.copy(), O0.copy()
    k = 0

    for i in range(N):
        if i % cfg.stride == 0:
            Qh[k] = Q
            Oh[k] = O
            th[k] = i * cfg.dt
            k += 1

        ti = i * cfg.dt
        dQ, dO = rhs_reg_qftsmc(ti, Q, O, cfg, qcfg, dist_on)

        Q = Q + cfg.dt * dQ
        Q = Q / np.linalg.norm(Q)
        O = O + cfg.dt * dO

    Qh[k] = Q
    Oh[k] = O
    th[k] = cfg.T
    return th[:k + 1], Qh[:k + 1], Oh[:k + 1]


def postprocess_qftsmc(t: np.ndarray, Qh: np.ndarray, Oh: np.ndarray,
                       cfg: TorresConfig, qcfg: QFTSMCConfig):
    tau = np.zeros_like(Oh)
    Sq_hist = np.zeros_like(Oh)
    dist_hist = np.zeros(len(t))
    for k in range(len(t)):
        tau[k], Sq_hist[k] = ctrl_reg_qftsmc(Qh[k], Oh[k], t[k], cfg, qcfg)
        dist_hist[k] = np.linalg.norm(dist(Oh[k], Qh[k, 1:], t[k], cfg, active=True))
    return tau, Sq_hist, dist_hist
