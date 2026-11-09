"""
Quaternion PD controller baseline for attitude regulation.

State convention (same as the rest of the simulator):
    Q = [q0, q1, q2, q3]   (scalar first)
    O = [w1, w2, w3]

Control law:
    tau = -Kq * q_v - Kw * w
"""

from dataclasses import dataclass
import numpy as np

from controller_torres import TorresConfig, qprod, dist


@dataclass
class PDConfig:
    Kq: float = 15.0
    Kw: float = 8.0
    tau_clip: float = 120.0

# Simple PD using quaternions
#def ctrl_pd(Q, O, cfg: TorresConfig, pcfg: PDConfig):
#
#    qv = Q[1:]
#
#    tau = -pcfg.Kq * qv - pcfg.Kw * O
#
#    tau = np.clip(tau, -pcfg.tau_clip, pcfg.tau_clip)
#
#    return tau

# Geometric control
def ctrl_pd(Q, O, cfg: TorresConfig, pcfg: PDConfig):
    R = cfg.Rq(Q) if hasattr(cfg, "Rq") else None
    if R is None:
        from controller_torres import Rq
        R = Rq(Q)

    Rd = np.eye(3)
    Od = np.zeros(3)

    eR = 0.5 * vee(Rd.T @ R - R.T @ Rd)
    eO = O - R.T @ Rd @ Od

    tau = (
        -pcfg.Kq * eR
        -pcfg.Kw * eO
        + np.cross(O, cfg.J @ O)
    )

    tau = np.clip(tau, -pcfg.tau_clip, pcfg.tau_clip)
    return tau

def rhs_reg_pd(t, Q, O, cfg: TorresConfig, pcfg: PDConfig, dist_on=True):

    tau = ctrl_pd(Q, O, cfg, pcfg)

    Delta = dist(O, Q[1:], t, cfg, active=dist_on)

    Qdot = 0.5 * qprod(Q, np.array([0.0, O[0], O[1], O[2]]))

    Odot = cfg.Ji @ (-np.cross(O, cfg.J @ O) + tau + Delta)

    return Qdot, Odot


def simulate_pd(Q0, O0, cfg: TorresConfig, pcfg: PDConfig, dist_on=True):

    N = int(cfg.T / cfg.dt)

    Qh = np.zeros((N // cfg.stride + 2, 4))
    Oh = np.zeros((N // cfg.stride + 2, 3))
    th = np.zeros(N // cfg.stride + 2)

    Q = Q0.copy()
    O = O0.copy()

    k = 0

    for i in range(N):

        if i % cfg.stride == 0:
            Qh[k] = Q
            Oh[k] = O
            th[k] = i * cfg.dt
            k += 1

        ti = i * cfg.dt

        dQ1, dO1 = rhs_reg_pd(ti, Q, O, cfg, pcfg, dist_on)
        dQ2, dO2 = rhs_reg_pd(ti + cfg.dt / 2, Q + cfg.dt/2 * dQ1, O + cfg.dt/2 * dO1, cfg, pcfg, dist_on)
        dQ3, dO3 = rhs_reg_pd(ti + cfg.dt / 2, Q + cfg.dt/2 * dQ2, O + cfg.dt/2 * dO2, cfg, pcfg, dist_on)
        dQ4, dO4 = rhs_reg_pd(ti + cfg.dt, Q + cfg.dt * dQ3, O + cfg.dt * dO3, cfg, pcfg, dist_on)

        Q = Q + cfg.dt/6 * (dQ1 + 2*dQ2 + 2*dQ3 + dQ4)
        Q = Q / np.linalg.norm(Q)

        O = O + cfg.dt/6 * (dO1 + 2*dO2 + 2*dO3 + dO4)

    Qh[k] = Q
    Oh[k] = O
    th[k] = cfg.T

    return th[:k+1], Qh[:k+1], Oh[:k+1]


def postprocess_pd(t, Qh, Oh, cfg: TorresConfig, pcfg: PDConfig):

    tau = np.zeros_like(Oh)
    dist_hist = np.zeros(len(t))

    for k in range(len(t)):

        tau[k] = ctrl_pd(Qh[k], Oh[k], cfg, pcfg)

        dist_hist[k] = np.linalg.norm(
            dist(Oh[k], Qh[k,1:], t[k], cfg, active=True)
        )

    return tau, dist_hist

### Auxiliares para el control geometrico ####

def vee(S):
    return np.array([
        S[2, 1],
        S[0, 2],
        S[1, 0]
    ])