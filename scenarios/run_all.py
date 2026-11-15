#!/usr/bin/env python3
"""Run the full scenario matrix sequentially (one SITL instance at a time).

  S1: 4 controllers (+ QFTSMC boundary layer)
  S2: 90/120/150 deg x 4 controllers (+ QFTSMC b.l. at 90)
  S3: period 6 s and 4 s x 4 controllers
  S4: optional (run_s4.py), 4 controllers
  S5: analytic tracking reference of the paper (run_s5.py), 4 controllers + feedforward variants

Skips runs whose ULog already exists unless --force.  Each run is its own process so a
crash never stops the matrix; failures are listed at the end.

Usage: python3 scenarios/run_all.py [--scenarios s1 s2 s3 s4] [--controllers ...] [--force]
"""
import argparse, subprocess, sys, time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
CTRLS = ["lipschitz", "native", "pd", "ftsmc"]


def run(cmd, log_name):
    t0 = time.time()
    print(">>", " ".join(cmd[3:]), flush=True)
    r = subprocess.run(cmd, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=1200)
    print(f"   exit {r.returncode} in {time.time()-t0:.0f} s", flush=True)
    return r.returncode == 0 and log_name.exists()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenarios", nargs="+", default=["s1", "s2", "s3", "s4", "s5", "s6", "wind"])
    ap.add_argument("--controllers", nargs="+", default=CTRLS)
    ap.add_argument("--angles", nargs="+", type=int, default=[90, 120, 150])
    ap.add_argument("--periods", nargs="+", type=int, default=[6, 4])
    ap.add_argument("--force", action="store_true")
    ap.add_argument("--record", action="store_true", help="record cameras for the video in every run")
    a = ap.parse_args()
    py = [sys.executable, "-W", "ignore"]
    rec = ["--record"] if a.record else []
    jobs = []
    if "s1" in a.scenarios:
        for c in a.controllers + (["ftsmc_bl"] if "ftsmc" in a.controllers else []):
            jobs.append((py + [str(ROOT / "scenarios/run_s1.py"), "--controller", c] + rec, ROOT / f"logs/s1/{c}.ulg"))
    if "s2" in a.scenarios:
        for ang in a.angles:
            for c in a.controllers + (["ftsmc_bl"] if ("ftsmc" in a.controllers and ang == 90) else []):
                jobs.append((py + [str(ROOT / "scenarios/run_s2.py"), "--controller", c, "--angle", str(ang)] + rec, ROOT / f"logs/s2/{c}_{ang}.ulg"))
    if "s3" in a.scenarios:
        for per in a.periods:
            for c in a.controllers:
                jobs.append((py + [str(ROOT / "scenarios/run_s3.py"), "--controller", c, "--period", str(per)] + rec, ROOT / f"logs/s3/{c}_T{per}.ulg"))
            if "lipschitz" in a.controllers:  # proposed without dOmega_d feedforward (SPEC S3: report both)
                jobs.append((py + [str(ROOT / "scenarios/run_s3.py"), "--controller", "lipschitz_ff1", "--period", str(per)] + rec, ROOT / f"logs/s3/lipschitz_ff1_T{per}.ulg"))
            for c in a.controllers + (["lipschitz_ff1"] if "lipschitz" in a.controllers else []):  # yaw held: isolates the tilt tracking from the yaw-authority limit
                jobs.append((py + [str(ROOT / "scenarios/run_s3.py"), "--controller", c, "--period", str(per), "--yaw-mode", "hold"] + rec, ROOT / f"logs/s3/{c}_T{per}_yawhold.ulg"))
    if "wind" in a.scenarios:
        for c in a.controllers + (["lipschitz_ff1"] if "lipschitz" in a.controllers else []):
            jobs.append((py + [str(ROOT / "scenarios/run_s1.py"), "--controller", c, "--world", "quat_att_wind", "--model", "x500_wind",
                               "--schedule", str(ROOT / "scenarios/wind.yaml"), "--outdir", "s1_wind"], ROOT / f"logs/s1_wind/{c}.ulg"))
    if "s5" in a.scenarios:   # analytic tracking reference (exact feedforward), plus the feedforward variants
        for c in list(a.controllers) + ["lipschitz_ff1", "lipschitz_ff0"]:
            jobs.append((py + [str(ROOT / "scenarios/run_s5.py"), "--controller", c] + rec, ROOT / f"logs/s5/{c}.ulg"))
    if "s6" in a.scenarios:   # slung load; plus the fixed-camera S3 run used by the video
        for c in list(a.controllers) + ["lipschitz_ff1"]:
            jobs.append((py + [str(ROOT / "scenarios/run_s6.py"), "--controller", c, "--alt", "2.0"] + rec, ROOT / f"logs/s6/{c}.ulg"))
        jobs.append((py + [str(ROOT / "scenarios/run_s3.py"), "--controller", "lipschitz_ff1", "--period", "6", "--yaw-mode", "hold", "--camera", "top",
                           "--outdir", "s3_top"] + rec, ROOT / "logs/s3_top/lipschitz_ff1_T6_yawhold.ulg"))
        for ang in (90, 120, 150):   # S2 re-run with the centred follow camera used by the video
            jobs.append((py + [str(ROOT / "scenarios/run_s2.py"), "--controller", "lipschitz", "--angle", str(ang), "--follow-tau", "0.04",
                               "--outdir", "s2_cam"] + rec, ROOT / f"logs/s2_cam/lipschitz_{ang}.ulg"))
    if "s4" in a.scenarios and (ROOT / "scenarios/run_s4.py").exists():
        for c in a.controllers:
            jobs.append((py + [str(ROOT / "scenarios/run_s4.py"), "--controller", c] + rec, ROOT / f"logs/s4/{c}.ulg"))
    failed = []
    for cmd, ulg in jobs:
        if ulg.exists() and not a.force:
            print("skip (exists)", ulg.name); continue
        if not run(cmd, ulg):
            failed.append(" ".join(cmd[3:]))
    print("done.", f"{len(failed)} failed:" if failed else "all runs produced a log.")
    for f in failed:
        print("  ", f)


if __name__ == "__main__":
    main()
