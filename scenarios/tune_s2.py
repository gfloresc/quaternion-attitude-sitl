#!/usr/bin/env python3
"""Baseline tuning on S2 at 90 deg (PROMPT: same torque budget, same t_s target as the proposed
controller).  Runs run_s2.py for each candidate parameter set and prints t_s, peak torque,
saturation.  Candidates are listed here so the procedure is reproducible.

Usage: python3 scenarios/tune_s2.py pd|ftsmc [--speed 2]
"""
import argparse, json, subprocess, sys
from pathlib import Path
ROOT = Path(__file__).resolve().parents[1]

CANDIDATES = {
    "pd": [  # Kq [N m], Kw [N m s]; Kq*0.5 <= 1.3 N m at 90 deg (e_R = 0.5 sin 90)
        dict(MC_QPD_KQ=1.5, MC_QPD_KW=0.20),
        dict(MC_QPD_KQ=1.0, MC_QPD_KW=0.20), dict(MC_QPD_KQ=1.2, MC_QPD_KW=0.25),  # slower candidates: match t_s of the proposed law dict(MC_QPD_KQ=2.0, MC_QPD_KW=0.25),
        dict(MC_QPD_KQ=2.5, MC_QPD_KW=0.30), dict(MC_QPD_KQ=2.0, MC_QPD_KW=0.35),
        dict(MC_QPD_KQ=2.5, MC_QPD_KW=0.40),
    ],
    "ftsmc": [  # surface (a1, a2) sets the rate on the surface; reaching (ups, b1, b2) the torque
        dict(MC_QSM_A1=2.0, MC_QSM_A2=1.0, MC_QSM_UPS=0.10, MC_QSM_B1=0.10, MC_QSM_B2=0.05),
        dict(MC_QSM_A1=2.5, MC_QSM_A2=1.0, MC_QSM_UPS=0.15, MC_QSM_B1=0.15, MC_QSM_B2=0.05),
        dict(MC_QSM_A1=3.0, MC_QSM_A2=1.5, MC_QSM_UPS=0.15, MC_QSM_B1=0.20, MC_QSM_B2=0.08),
        dict(MC_QSM_A1=2.5, MC_QSM_A2=1.0, MC_QSM_UPS=0.25, MC_QSM_B1=0.25, MC_QSM_B2=0.08),
    ],
}

def main():
    ap = argparse.ArgumentParser(); ap.add_argument("controller", choices=list(CANDIDATES)); ap.add_argument("--speed", type=float, default=2.0)
    ap.add_argument("--only", type=int, nargs="*", default=None)
    a = ap.parse_args()
    results = []
    for i, cand in enumerate(CANDIDATES[a.controller]):
        if a.only is not None and i not in a.only:
            continue
        tag = f"tune{i}"
        cmd = [sys.executable, "-W", "ignore", "-u", str(ROOT / "scenarios/run_s2.py"), "--controller", a.controller, "--angle", "90",
               "--speed", str(a.speed), "--tag", tag, "--override"] + [f"{k}={v}" for k, v in cand.items()]
        print(">>", i, cand, flush=True)
        subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=900)
        ulg = ROOT / "logs/s2" / f"{a.controller}_90_{tag}.ulg"
        if not ulg.exists():
            print("   no log"); continue
        out = subprocess.run([sys.executable, str(ROOT / "analysis/compare_s2.py"), str(ulg), "--angle", "90"], capture_output=True, text=True).stdout
        line = [l for l in out.splitlines() if l.startswith("ts_5pct_s") or l.startswith("peak_tau_i") or l.startswith("altitude")]
        print("   " + " | ".join(line), flush=True)
        results.append(dict(candidate=cand, report=line))
    json.dump(results, open(ROOT / "logs/s2" / f"tuning_{a.controller}.json", "w"), indent=2)

if __name__ == "__main__":
    main()
