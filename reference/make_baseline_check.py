"""Open-loop check data for the two baseline cores (PD, QFTSMC raw).

Random regulation samples (Q, Omega) with the x500 inertia; torques from the
Python baselines (unsaturated).  The C++ headers must reproduce them.

Usage: python make_baseline_check.py [--outdir reference]
"""
import argparse, csv, os
import numpy as np
from controller_torres import TorresConfig
from controller_pd import PDConfig, ctrl_pd
from controller_qftsmc_raw import QFTSMCConfig, ctrl_reg_qftsmc

ap = argparse.ArgumentParser(); ap.add_argument("--outdir", default="reference"); a = ap.parse_args()
rng = np.random.default_rng(11)
cfg = TorresConfig(J=np.diag([0.02166666666666667, 0.02166666666666667, 0.04]))
pcfg = PDConfig(Kq=1.0, Kw=0.2, tau_clip=1e9)
qcfg = QFTSMCConfig()

cols = ["q0","q1","q2","q3","w1","w2","w3","pd1","pd2","pd3","sm1","sm2","sm3","S1","S2","S3"]
path = os.path.join(a.outdir, "baseline_check.csv")
with open(path, "w", newline="") as f:
    w = csv.writer(f); w.writerow(cols)
    for _ in range(2000):
        Q = rng.normal(size=4); Q /= np.linalg.norm(Q)
        if Q[0] < 0: Q = -Q
        O = rng.uniform(-3, 3, 3)
        tpd = ctrl_pd(Q, O, cfg, pcfg)
        tsm, S = ctrl_reg_qftsmc(Q, O, 0.0, cfg, qcfg)
        w.writerow([*Q, *O, *tpd, *tsm, *S])
print("wrote", path)
