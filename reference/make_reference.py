"""Reference data for the PX4 SITL implementation.

Writes three CSV files (all at 1 kHz, scalar-first quaternions, body rates):

  law_check.csv       open-loop check of the control law: random (Q, Omega, Q_d,
                      Omega_d, dOmega_d) samples and the torque tau from Eq. (43).
                      The PX4 module fed with the same inputs must reproduce tau
                      to floating-point precision (|err| < 1e-5 N m in float32).
  reference_paper.csv closed-loop regulation + tracking with the PAPER parameters
                      (Table II: J = 0.1 I, k3 = 100, ...). Reproduces Figs. 1 and 4.
  reference_x500.csv  closed-loop regulation (90 deg) + tracking with the x500
                      inertia and the candidate gains of SPEC.md Sec. 6. This is the
                      run the SITL closed loop must be compared against.

Usage:  python make_reference.py [--outdir reference]
"""
import argparse, csv, os
import numpy as np
from controller_torres import TorresConfig, desired, rhs_reg, rhs_trk, simulate, qprod, qinv, Rq, hat, dist, ctrl_reg, ctrl_trk
from metrics import V_cross

ap = argparse.ArgumentParser(); ap.add_argument("--outdir", default="reference"); args = ap.parse_args()
os.makedirs(args.outdir, exist_ok=True)
rng = np.random.default_rng(7)

def cfg_paper():
    c = TorresConfig(); c.k1, c.k3, c.k4, c.kap, c.b = 5.0, 100.0, 13.0, 14.0, 0.3
    c.eta1 = c.eta2 = 3.0; c.dt, c.stride = 1e-4, 10; return c

def cfg_x500():
    c = TorresConfig(J=np.diag([0.02166666666666667, 0.02166666666666667, 0.04]))
    c.k1, c.k3, c.k4, c.kap, c.b = 0.05, 2.0, 0.35, 0.3, 0.05
    c.d_w = c.d_q = 0.05; c.eta1 = c.eta2 = c.eta3 = c.eta4 = 1.0
    c.tau_clip = 1.3; c.dt, c.stride = 1e-4, 10; return c

def random_unit_quat():
    q = rng.normal(size=4); q /= np.linalg.norm(q)
    return q if q[0] >= 0 else -q

# ─────────────────────────── law_check.csv ────────────────────────────────────
def law_check(c, path, n=2000):
    cols = ["q0","q1","q2","q3","w1","w2","w3","qd0","qd1","qd2","qd3","wd1","wd2","wd3","wdd1","wdd2","wdd3",
            "qe0","qe1","qe2","qe3","wt1","wt2","wt3","tau1","tau2","tau3"]
    with open(path, "w", newline="") as f:
        w = csv.writer(f); w.writerow(cols)
        for _ in range(n):
            Q = random_unit_quat(); O = rng.uniform(-3, 3, 3)
            Qd = random_unit_quat(); Wd = rng.uniform(-3, 3, 3); Wdd = rng.uniform(-10, 10, 3)
            Qe = qprod(qinv(Qd), Q); Qe /= np.linalg.norm(Qe)
            q0e, qe = Qe[0], Qe[1:]; Re = Rq(Qe); Ot = O - Re.T @ Wd
            tau = (np.cross(O, c.J @ O) - c.J @ (hat(O) @ (Re.T @ Wd)) + c.J @ (Re.T @ Wdd)
                   - c.k1 * np.diag(np.abs(Ot)) @ qe - c.kap * Ot * np.sqrt(max(1 - q0e, 0.0))
                   - c.k3 * qe - c.k4 * Ot)                      # Eq. (43), unsaturated
            w.writerow([*Q, *O, *Qd, *Wd, *Wdd, *Qe, *Ot, *tau])
    print("wrote", path)

# ─────────────────────────── closed-loop reference ────────────────────────────
def closed_loop(c, Q0, O0, Q0t, O0t, path, dist_on=True):
    cols = ["run","t","q0","q1","q2","q3","w1","w2","w3","qd0","qd1","qd2","qd3","wd1","wd2","wd3","wdd1","wdd2","wdd3",
            "qe0","qe1","qe2","qe3","wt1","wt2","wt3","tau1","tau2","tau3","d1","d2","d3","V"]
    rows = []
    t, Q, O = simulate(rhs_reg, Q0, O0, c, dist_on)
    for k in range(len(t)):
        tau = ctrl_reg(Q[k], O[k], t[k], c); d = dist(O[k], Q[k,1:], t[k], c, active=dist_on)
        V = V_cross(Q[k,0], Q[k,1:], O[k], c)
        rows.append(["reg", t[k], *Q[k], *O[k], 1,0,0,0, 0,0,0, 0,0,0, *Q[k], *O[k], *tau, *d, V])
    t, Q, O = simulate(rhs_trk, Q0t, O0t, c, dist_on)
    for k in range(len(t)):
        Qd, Wd, Wdd = desired(t[k], c)
        tau, Qe, Ot = ctrl_trk(Q[k], O[k], t[k], c); d = dist(Ot, Qe[1:], t[k], c, active=dist_on)
        V = V_cross(Qe[0], Qe[1:], Ot, c)
        rows.append(["trk", t[k], *Q[k], *O[k], *Qd, *Wd, *Wdd, *Qe, *Ot, *tau, *d, V])
    with open(path, "w", newline="") as f:
        w = csv.writer(f); w.writerow(cols); w.writerows(rows)
    print("wrote", path, len(rows), "rows")

def ic_reg(deg, O0):
    a = np.radians(deg); ax = np.ones(3)/np.sqrt(3)
    return np.array([np.cos(a/2), *(np.sin(a/2)*ax)]), np.array(O0)
def ic_trk(c, deg, O0):
    Qd0, _, _ = desired(0.0, c); a = np.radians(deg); ax = np.ones(3)/np.sqrt(3)
    Q0 = qprod(Qd0, np.array([np.cos(a/2), *(np.sin(a/2)*ax)])); Q0 /= np.linalg.norm(Q0)
    return Q0, np.array(O0)

if __name__ == "__main__":
    cp = cfg_paper(); cx = cfg_x500()
    for name, c in [("paper", cp), ("x500", cx)]:
        print(f"[{name}] beta_q={c.beta_q:.4f} beta_w={c.beta_w:.4f} lambda={c.lam_exp:.5f}")
        assert c.beta_q > 0 and c.beta_w > 0
    law_check(cx, os.path.join(args.outdir, "law_check.csv"))
    Q0, O0 = ic_reg(170, [0.5, -0.7, 0.3]); Q0t, O0t = ic_trk(cp, 140, [0.4, -0.5, 0.3])
    closed_loop(cp, Q0, O0, Q0t, O0t, os.path.join(args.outdir, "reference_paper.csv"))
    # x500: the paper disturbance (tens of N m) is two orders of magnitude above the x500
    # torque budget; the x500 reference is run WITHOUT the paper disturbance. The SITL
    # disturbance is defined in SPEC.md Sec. 7 and must be scaled to the vehicle.
    Q0, O0 = ic_reg(90, [0.0, 0.0, 0.0]); Q0t, O0t = ic_trk(cx, 60, [0.0, 0.0, 0.0])
    closed_loop(cx, Q0, O0, Q0t, O0t, os.path.join(args.outdir, "reference_x500.csv"), dist_on=False)
