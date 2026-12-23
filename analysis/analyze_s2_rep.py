#!/usr/bin/env python3
"""Statistics of the repeated S2 recoveries (logs/s2_rep, flown by scenarios/run_s2_rep.py).

Table IV of the paper: mean over the first 5 flights with a clean start (within 5 deg of the
commanded roll, at most 0.6 rad/s). The statistics over all the flights are written as well.
Output: analysis/out/s2_rep_metrics.json (per-flight values, means, deviations, and the flight
with the median settling time, which analysis/figures_paper.py plots).

Usage: python3 analysis/analyze_s2_rep.py
"""
import json, re, sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
import analyze_s2 as s2

LOGS = s2.ROOT / "logs" / "s2_rep"
CTRLS = ["lipschitz", "native", "pd", "ftsmc"]
ANGLES = [90, 120, 150]
MAX_ANGLE_ERR, MAX_RATE, N = 5.0, 0.6, 5
KEYS = ["angle0_deg", "rho", "ts_5pct", "ts_abs005", "w_max", "tau_max", "TV_tau", "alt_loss", "sat_frac"]


def measure(c, ang, k):
    s2.SC = "s2_rep"; s2.OUT.mkdir(parents=True, exist_ok=True)
    return s2.analyze(LOGS / f"{c}_{ang}_r{k}.ulg", ang)


def is_clean(m, ang):
    return bool(abs(m["angle0_deg"] - ang) <= MAX_ANGLE_ERR and m["rho"] <= MAX_RATE)


def stats(rows):
    return {k: dict(mean=float(np.mean([r[k] for r in rows])), std=float(np.std([r[k] for r in rows], ddof=1)),
                    min=float(min(r[k] for r in rows)), max=float(max(r[k] for r in rows))) for k in KEYS}


def main():
    out = {}
    for ang in ANGLES:
        for c in CTRLS:
            ks = sorted(int(m.group(1)) for f in LOGS.glob(f"{c}_{ang}_r*.ulg") if (m := re.fullmatch(rf"{c}_{ang}_r(\d+)", f.stem)))
            rows = []
            for k in ks:
                m = measure(c, ang, k); rows.append(dict(flight=k, clean=is_clean(m, ang), **{x: m[x] for x in KEYS}))
            used = [r for r in rows if r["clean"]][:N]
            if len(used) < 2:
                print(f"skip {c} {ang}: {len(used)} clean flights"); continue
            med = sorted(used, key=lambda r: (r["ts_5pct"], r["flight"]))[len(used) // 2]["flight"]
            s, al = stats(used), stats(rows)
            out.setdefault(str(ang), {})[c] = dict(used=[r["flight"] for r in used], median_flight=med, clean=s, all=al, flights=rows)
            print(f"{ang:3d} {c:9s} {len(used)} of {len(rows)} flights | " + " | ".join(f"{x} {s[x]['mean']:.2f} ± {s[x]['std']:.2f}" for x in ["ts_5pct", "w_max", "tau_max", "TV_tau"])
                  + f" | all: ts {al['ts_5pct']['mean']:.2f} ± {al['ts_5pct']['std']:.2f} | median r{med}")
    json.dump(out, open(s2.OUT / "s2_rep_metrics.json", "w"), indent=1)
    print("wrote", s2.OUT / "s2_rep_metrics.json")


if __name__ == "__main__":
    main()
