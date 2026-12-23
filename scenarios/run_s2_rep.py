#!/usr/bin/env python3
"""Repeated S2 recoveries (Table IV of the paper): flies each controller and angle, in random
order, until it has N flights with a clean start.

A start is clean when the vehicle is within 5 deg of the commanded roll and its body rate is at
most 0.6 rad/s when the controller under test takes over (analysis/analyze_s2_rep.py). The rule is
the same for every controller and does not look at the result. All flights are kept.

Logs: logs/s2_rep/<controller>_<angle>_r<k>.ulg, progress in logs/s2_rep/runs.log.
Resumes where it stopped.

Usage: python3 scenarios/run_s2_rep.py [--flights 5] [--max-tries 20]
"""
import argparse, json, random, shutil, subprocess, sys, time
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "analysis"))
from analyze_s2_rep import CTRLS, ANGLES, LOGS, is_clean, measure

ap = argparse.ArgumentParser()
ap.add_argument("--flights", type=int, default=5)
ap.add_argument("--max-tries", type=int, default=20)
a = ap.parse_args()
LOGS.mkdir(parents=True, exist_ok=True)
random.seed(1)


def say(msg):
    msg = time.strftime("%H:%M:%S ") + msg
    print(msg, flush=True)
    with open(LOGS / "runs.log", "a") as f:
        f.write(msg + "\n")


def check(c, ang, k):
    m = measure(c, ang, k)
    return is_clean(m, ang), f"start {m['angle0_deg']:.1f} deg, {m['rho']:.2f} rad/s; t_s {m['ts_5pct']:.3f} s"


good = {(c, ang): 0 for c in CTRLS for ang in ANGLES}
for k in range(1, a.max_tries + 1):
    todo = [x for x in good if good[x] < a.flights]
    random.shuffle(todo)
    for c, ang in todo:
        name = f"{c}_{ang}_r{k}"; ulg = LOGS / f"{name}.ulg"
        if not ulg.exists():
            try:
                subprocess.run([sys.executable, "-W", "ignore", str(ROOT / "scenarios/run_s2.py"), "--controller", c, "--angle", str(ang),
                                "--outdir", "s2_rep", "--tag", f"r{k}"], cwd=ROOT, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, timeout=300)
            except subprocess.TimeoutExpired:
                say(f"{name} TIMEOUT"); continue
            shutil.rmtree(LOGS / f"{name}_sim", ignore_errors=True)
            run = LOGS / f"{name}_run.json"
            err = json.load(open(run)).get("error") if run.exists() else "no run file"
            if err or not ulg.exists():
                say(f"{name} ERROR {err}")
                if ulg.exists():
                    ulg.rename(LOGS / f"{name}_failed.ulg")
                continue
        ok, txt = check(c, ang, k)
        good[c, ang] += ok
        say(f"{name} {'clean' if ok else 'off-start'} {txt}")
say("DONE " + ", ".join(f"{c}_{ang}: {n}" for (c, ang), n in good.items()))
