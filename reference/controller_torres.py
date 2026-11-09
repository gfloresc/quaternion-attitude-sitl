"""Torres attitude controller and simulation helpers.

Split from the original monolithic script while preserving behavior.
"""
from __future__ import annotations

from dataclasses import dataclass, field
import numpy as np


# ── Quaternion utilities ─────────────────────────────────────────────────────
def qprod(Q1: np.ndarray, Q2: np.ndarray) -> np.ndarray:
    s = Q1[0] * Q2[0] - Q1[1] * Q2[1] - Q1[2] * Q2[2] - Q1[3] * Q2[3]
    v = Q1[0] * Q2[1:] + Q2[0] * Q1[1:] + np.array([
        Q1[2] * Q2[3] - Q1[3] * Q2[2],
        Q1[3] * Q2[1] - Q1[1] * Q2[3],
        Q1[1] * Q2[2] - Q1[2] * Q2[1],
    ])
    return np.array([s, *v])


def qinv(Q: np.ndarray) -> np.ndarray:
    return np.array([Q[0], -Q[1], -Q[2], -Q[3]])


def hat(v: np.ndarray) -> np.ndarray:
    return np.array([
        [0.0, -v[2], v[1]],
        [v[2], 0.0, -v[0]],
        [-v[1], v[0], 0.0],
    ])


def Rq(Q: np.ndarray) -> np.ndarray:
    q0, q = Q[0], Q[1:]
    return np.eye(3) + 2 * q0 * hat(q) + 2 * hat(q) @ hat(q)


@dataclass
class TorresConfig:
    J: np.ndarray = field(default_factory=lambda: np.diag([0.1, 0.1, 0.1]))
    k3: float = 100.0 #88
    k4: float = 13#9.0 #14
    k1: float = 15.0
    kap: float = 14.0 #para omega
    b: float = 0.3
    d_w: float = 0.5
    d_q: float = 0.3
    eta1: float = 1.0
    eta2: float = 1.0
    eta3: float = 1.0
    eta4: float = 1.0
    tau_clip: float = 120.0
    T: float = 5.0
    dt: float = 0.001
    stride: int = 10

    def __post_init__(self):
        self.J = np.array(self.J, dtype=float)
        self.Ji = np.linalg.inv(self.J)
        self.lam_M = float(np.max(np.diag(self.J)))

    @property
    def beta_q(self) -> float:
        return (
            self.b * self.k3
            - self.b * self.k4 * self.eta1 / 2
            - self.b * self.kap * self.eta2 / 2
            - self.d_q * self.eta3 / 2
            - self.b * self.d_q
            - self.b * self.d_w * self.eta4 / 2
        )

    @property
    def beta_w(self) -> float:
        return (
            self.k4
            - self.k1
            - self.b * self.lam_M
            - self.b * self.k4 / (2 * self.eta1)
            - self.b * self.kap / (2 * self.eta2)
            - self.d_w
            - self.d_q / (2 * self.eta3)
            - self.b * self.d_w / (2 * self.eta4)
        )

    @property
    def c2(self) -> float:
        return max(2 * self.k3, self.lam_M / 2) + self.b * self.lam_M

    @property
    def lam_exp(self) -> float:
        m = min(self.beta_q, self.beta_w)
        return m / self.c2 if m > 0 else 0.0


def default_initial_conditions() -> tuple[np.ndarray, np.ndarray, np.ndarray, np.ndarray]:
    ang0 = np.radians(190)
    ax0 = np.array([1.0, 1.0, 1.0]) / np.sqrt(3)
    Q0 = np.array([np.cos(ang0 / 2), *(np.sin(ang0 / 2) * ax0)])
    O0 = np.array([0.5, -0.7, 0.3])

    cfg = TorresConfig()
    Qd0, _, _ = desired(0.0, cfg)
    ang_e = np.radians(140)
    ax_e = np.array([1.0, 1.0, 1.0]) / np.sqrt(3)
    dQ0 = np.array([np.cos(ang_e / 2), *(np.sin(ang_e / 2) * ax_e)])
    Q0t = qprod(Qd0, dQ0)
    Q0t /= np.linalg.norm(Q0t)
    O0t = np.array([0.4, -0.5, 0.3])
    return Q0, O0, Q0t, O0t

"""
# esta perturbacion exita los modos deslizantes
def dist(O, qv, t, cfg, active=True):
    if not active:
        return np.zeros(3)

    d = np.array([0.4, -0.3, 0.2])

    # pulsos persistentes cerca del régimen estacionario
    if 4.00 <= t < 4.03:
        d += np.array([ 16.0, -12.0,  10.0])
    if 4.06 <= t < 4.09:
        d += np.array([-16.0,  12.0, -10.0])
    if 4.12 <= t < 4.15:
        d += np.array([ 16.0, -12.0,  10.0])
    if 4.18 <= t < 4.21:
        d += np.array([-16.0,  12.0, -10.0])
    if 4.24 <= t < 4.27:
        d += np.array([ 16.0, -12.0,  10.0])
    if 4.30 <= t < 4.33:
        d += np.array([-16.0,  12.0, -10.0])

    return d
"""

def dist(O, qv, t, cfg, active=True):
    if not active:
        return np.zeros(3)

    d = np.array([0.4, -0.3, 0.2], dtype=float)

    # impulsos rectangulares no diferenciables en tiempos intermedios
    pulses = [
        (0.85, 0.89, np.array([ 10.0, -8.0,  7.0])),
        (0.92, 0.96, np.array([-10.0,  8.0, -7.0])),

        (1.65, 1.70, np.array([-12.0,  9.0, -8.0])),
        (1.73, 1.78, np.array([ 12.0, -9.0,  8.0])),

        (2.75, 2.80, np.array([ 14.0, -10.0,  9.0])),
        (2.83, 2.88, np.array([-14.0,  10.0, -9.0])),

        (3.35, 3.40, np.array([-11.0, -10.0,  9.0])),
        (3.43, 3.48, np.array([ 11.0,  10.0, -9.0])),

        # tren persistente cerca del régimen estacionario
        (4.00, 4.03, np.array([ 16.0, -12.0,  10.0])),
        (4.06, 4.09, np.array([-16.0,  12.0, -10.0])),
        (4.12, 4.15, np.array([ 16.0, -12.0,  10.0])),
        (4.18, 4.21, np.array([-16.0,  12.0, -10.0])),
        (4.24, 4.27, np.array([ 16.0, -12.0,  10.0])),
        (4.30, 4.33, np.array([-16.0,  12.0, -10.0])),
    ]

    for t0, t1, amp in pulses:
        if t0 <= t < t1:
            d += amp

    return d

# ── Control laws ──────────────────────────────────────────────────────────────
def ctrl_reg(Q: np.ndarray, O: np.ndarray, t: float, cfg: TorresConfig) -> np.ndarray:
    q0, q = Q[0], Q[1:]
    tau = (
        np.cross(O, cfg.J @ O)
        - cfg.k1 * np.diag(np.abs(O)) @ q
        - cfg.kap * O * np.sqrt(max(1 - q0, 0))
        - cfg.k3 * q
        - cfg.k4 * O
    )
    return np.clip(tau, -cfg.tau_clip, cfg.tau_clip)


def desired(t: float, cfg: TorresConfig) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    om = 1.6
    A = np.pi / 2

    pz = A * np.sin(om * t)
    py = 0.5 * A * np.sin(2 * om * t)

    pz_d = A * om * np.cos(om * t)
    py_d = A * om * np.cos(2 * om * t)
    pz_dd = -A * om**2 * np.sin(om * t)
    py_dd = -2 * A * om**2 * np.sin(2 * om * t)

    Qz = np.array([np.cos(pz / 2), 0.0, 0.0, np.sin(pz / 2)])
    Qy = np.array([np.cos(py / 2), 0.0, np.sin(py / 2), 0.0])
    Qd = qprod(Qz, Qy)
    Qd /= np.linalg.norm(Qd)

    Wd = np.array([
        -pz_d * np.sin(py),
        py_d,
        pz_d * np.cos(py),
    ])

    Wdd = np.array([
        -pz_dd * np.sin(py) - pz_d * np.cos(py) * py_d,
        py_dd,
        pz_dd * np.cos(py) - pz_d * np.sin(py) * py_d,
    ])

    return Qd, Wd, Wdd


def ctrl_trk(Q: np.ndarray, O: np.ndarray, t: float, cfg: TorresConfig) -> tuple[np.ndarray, np.ndarray, np.ndarray]:
    Qd, Wd, Wdd = desired(t, cfg)
    Qe = qprod(qinv(Qd), Q)
    Qe /= np.linalg.norm(Qe)
    q0e, qe = Qe[0], Qe[1:]
    Re = Rq(Qe)
    Ot = O - Re.T @ Wd
    tau = (
        np.cross(O, cfg.J @ O)
        - cfg.J @ (hat(O) @ (Re.T @ Wd))
        + cfg.J @ (Re.T @ Wdd)
        - cfg.k1 * np.diag(np.abs(Ot)) @ qe
        - cfg.kap * Ot * np.sqrt(max(1 - q0e, 0))
        - cfg.k3 * qe
        - cfg.k4 * Ot
    )
    return np.clip(tau, -cfg.tau_clip, cfg.tau_clip), Qe, Ot


# ── ODE RHS ───────────────────────────────────────────────────────────────────
def rhs_reg(t: float, Q: np.ndarray, O: np.ndarray, cfg: TorresConfig, dist_on: bool):
    q = Q[1:]
    tau = ctrl_reg(Q, O, t, cfg)
    Delta = dist(O, q, t, cfg, active=dist_on)
    Qdot = 0.5 * qprod(Q, np.array([0.0, O[0], O[1], O[2]]))
    Odot = cfg.Ji @ (-np.cross(O, cfg.J @ O) + tau + Delta)
    return Qdot, Odot


def rhs_trk(t: float, Q: np.ndarray, O: np.ndarray, cfg: TorresConfig, dist_on: bool):
    tau, Qe, Ot = ctrl_trk(Q, O, t, cfg)
    Delta = dist(Ot, Qe[1:], t, cfg, active=dist_on)
    Qdot = 0.5 * qprod(Q, np.array([0.0, O[0], O[1], O[2]]))
    Odot = cfg.Ji @ (-np.cross(O, cfg.J @ O) + tau + Delta)
    return Qdot, Odot


# ── RK4 ───────────────────────────────────────────────────────────────────────
def simulate(rhs, Q0: np.ndarray, O0: np.ndarray, cfg: TorresConfig, dist_on: bool = True):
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
        dQ1, dO1 = rhs(ti, Q, O, cfg, dist_on)
        dQ2, dO2 = rhs(ti + cfg.dt / 2, Q + cfg.dt / 2 * dQ1, O + cfg.dt / 2 * dO1, cfg, dist_on)
        dQ3, dO3 = rhs(ti + cfg.dt / 2, Q + cfg.dt / 2 * dQ2, O + cfg.dt / 2 * dO2, cfg, dist_on)
        dQ4, dO4 = rhs(ti + cfg.dt, Q + cfg.dt * dQ3, O + cfg.dt * dO3, cfg, dist_on)
        Q = Q + cfg.dt / 6 * (dQ1 + 2 * dQ2 + 2 * dQ3 + dQ4)
        Q /= np.linalg.norm(Q)
        O = O + cfg.dt / 6 * (dO1 + 2 * dO2 + 2 * dO3 + dO4)
    Qh[k] = Q
    Oh[k] = O
    th[k] = cfg.T
    return th[:k + 1], Qh[:k + 1], Oh[:k + 1]


# ── Post-process ─────────────────────────────────────────────────────────────
def postprocess_reg(t: np.ndarray, Qh: np.ndarray, Oh: np.ndarray, cfg: TorresConfig, V_cross):
    tau = np.array([ctrl_reg(Qh[k], Oh[k], t[k], cfg) for k in range(len(t))])
    V = np.array([V_cross(Qh[k, 0], Qh[k, 1:], Oh[k], cfg) for k in range(len(t))])
    dn = np.array([np.linalg.norm(dist(Oh[k], Qh[k, 1:], t[k], cfg, active=True)) for k in range(len(t))])
    return tau, dn, V


def postprocess_trk(t: np.ndarray, Qh: np.ndarray, Oh: np.ndarray, cfg: TorresConfig, V_cross):
    Qe_arr = np.zeros_like(Qh)
    Ot_arr = np.zeros_like(Oh)
    tau_arr = np.zeros_like(Oh)
    for k in range(len(t)):
        tk, Qek, Otk = ctrl_trk(Qh[k], Oh[k], t[k], cfg)
        tau_arr[k] = tk
        Qe_arr[k] = Qek
        Ot_arr[k] = Otk
    V = np.array([V_cross(Qe_arr[k, 0], Qe_arr[k, 1:], Ot_arr[k], cfg) for k in range(len(t))])
    
    dist_vec = np.array([dist(Ot_arr[k], Qe_arr[k, 1:], t[k], cfg, active=True) for k in range(len(t))])
    dn = np.linalg.norm(dist_vec, axis=1)
    return tau_arr, dn, dist_vec, V, Qe_arr, Ot_arr
