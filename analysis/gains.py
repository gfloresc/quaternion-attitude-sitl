#!/usr/bin/env python3
"""Gain-condition check for the Lipschitz quaternion controller (SPEC Sec. 4).

Prints beta_q (54), beta_omega (55), c2, lambda and the barrier bound (59) for
the given gains, inertia and initial set (delta, rho).  Exit status is nonzero
if any condition fails, so it can be used as a guard in the scenario Makefile.

Usage:
  python3 analysis/gains.py                      # SPEC Sec. 6 candidate gains, x500
  python3 analysis/gains.py --k3 2.5 --delta 0.7 --rho 0.5
  python3 analysis/gains.py --json gains.json    # also dump the numbers
"""
import argparse, json, math, sys

X500_J = (0.021667, 0.021667, 0.040)


def conditions(J, k1, k3, k4, kap, b, d_w, d_q, eta, delta, rho):
    e1, e2, e3, e4 = eta
    lam_M, lam_m = max(J), min(J)
    beta_q = b*k3 - b*k4*e1/2 - b*kap*e2/2 - d_q*e3/2 - b*d_q - b*d_w*e4/2
    beta_w = (k4 - k1 - b*lam_M - b*k4/(2*e1) - b*kap/(2*e2) - d_w
              - d_q/(2*e3) - b*d_w/(2*e4))
    c2 = max(2*k3, lam_M/2) + b*lam_M
    lam = min(beta_q, beta_w)/c2 if min(beta_q, beta_w) > 0 else 0.0
    k3_bar = k3 - b**2*lam_M**2/(2*lam_m)
    k3_min = (lam_M*rho**2 + 2*b*lam_M*rho + (b**2*lam_M**2/lam_m)*(2-delta)) / (2*delta)
    return dict(beta_q=beta_q, beta_w=beta_w, c2=c2, lam=lam, k3_bar=k3_bar,
                k3_min_59=k3_min, delta=delta, rho=rho,
                ok=(beta_q > 0 and beta_w > 0 and k3 > k3_min and k3_bar > 0))


def main():
    ap = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    ap.add_argument("--J", type=float, nargs=3, default=X500_J)
    ap.add_argument("--k1", type=float, default=0.05)
    ap.add_argument("--k3", type=float, default=2.0)
    ap.add_argument("--k4", type=float, default=0.35)
    ap.add_argument("--kap", type=float, default=0.3)
    ap.add_argument("--b", type=float, default=0.05)
    ap.add_argument("--d_w", type=float, default=0.05)
    ap.add_argument("--d_q", type=float, default=0.05)
    ap.add_argument("--eta", type=float, nargs=4, default=(1, 1, 1, 1))
    ap.add_argument("--delta", type=float, default=math.cos(math.radians(90)/2),
                    help="min q0e(0); default cos(45 deg) = 90 deg initial error")
    ap.add_argument("--rho", type=float, default=0.0, help="max |Omega~(0)| rad/s")
    ap.add_argument("--json", help="write the numbers to this file")
    a = ap.parse_args()
    r = conditions(a.J, a.k1, a.k3, a.k4, a.kap, a.b, a.d_w, a.d_q, a.eta, a.delta, a.rho)
    print(f"gains: k1={a.k1} k3={a.k3} k4={a.k4} kappa={a.kap} b={a.b} "
          f"d_w={a.d_w} d_q={a.d_q} eta={tuple(a.eta)} J={tuple(a.J)}")
    print(f"beta_q   = {r['beta_q']:.4f}   (54)  {'OK' if r['beta_q']>0 else 'FAIL'}")
    print(f"beta_w   = {r['beta_w']:.4f}   (55)  {'OK' if r['beta_w']>0 else 'FAIL'}")
    print(f"c2       = {r['c2']:.4f}")
    print(f"lambda   = {r['lam']:.5f}  (V(t) <= V(0) e^-lambda t)")
    print(f"k3_bar   = {r['k3_bar']:.4f}   (must be > 0)")
    print(f"(59)     : k3 = {a.k3} > {r['k3_min_59']:.4f}  for delta={a.delta:.4f} "
          f"({math.degrees(2*math.acos(min(1,a.delta))):.1f} deg), rho={a.rho}  "
          f"{'OK' if a.k3 > r['k3_min_59'] else 'FAIL'}")
    if a.json:
        with open(a.json, "w") as f:
            json.dump(dict(gains=dict(k1=a.k1, k3=a.k3, k4=a.k4, kappa=a.kap, b=a.b,
                                      d_w=a.d_w, d_q=a.d_q, eta=list(a.eta), J=list(a.J)), **r), f, indent=2)
    sys.exit(0 if r["ok"] else 1)


if __name__ == "__main__":
    main()
