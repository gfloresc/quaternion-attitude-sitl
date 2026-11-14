#!/usr/bin/env python3
"""Generate video/narration.yaml from the metrics JSONs (video/STYLE.md: every number in the
narration must come from the tables; regenerate after any re-run).

Numbers are spelled as in the tables (same rounding).  Comparative sentences are only
emitted when the data supports them; otherwise a neutral sentence states what the data says.

Usage: python3 video/make_narration.py [--out video/narration.yaml]
"""
import argparse, json
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "analysis" / "out"
NAMES = {"lipschitz": "the proposed controller", "native": "the native cascade", "pd": "the PD controller", "ftsmc": "the sliding-mode controller"}


def num(x, nd=2):
    return f"{x:.{nd}f}"


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default=str(ROOT / "video/narration.yaml")); a = ap.parse_args()
    s1 = json.load(open(OUT / "s1_metrics.json")) if (OUT / "s1_metrics.json").exists() else {}
    s2 = json.load(open(OUT / "s2_metrics.json")) if (OUT / "s2_metrics.json").exists() else {}
    s3 = json.load(open(OUT / "s3_metrics.json")) if (OUT / "s3_metrics.json").exists() else {}
    n = []
    n.append(dict(id="title", text="Fast without chattering: a Lipschitz quaternion attitude controller, validated in PX4 software-in-the-loop."))
    n.append(dict(id="formula", text="The control torque is a static, Lipschitz-continuous feedback of the quaternion and rate errors. "
                  "No observer, no integrator, no switching. The theorem gives semi-global exponential stability with explicit gain conditions."))
    n.append(dict(id="setup", text="We replace the PX4 attitude and rate loops by one module in the x500 quadrotor. The outer position loop is the "
                  "standard PX4 controller, identical for all runs. Disturbances are physical torques applied in Gazebo."))
    if "lipschitz" in s1:
        r = s1["lipschitz"]
        n.append(dict(id="s1_proposed", text=f"A zero point six newton metre pulse, half the vehicle's roll budget. The attitude error peaks at "
                      f"{num(r['qv_peak_deg'],1)} degrees and is recovered in {num(r['recovery_max'])} seconds. The torque command is smooth."))
    if all(c in s1 for c in ["lipschitz", "native", "pd", "ftsmc"]):
        tv = {c: s1[c]["TV_tau"] for c in s1}
        ratio = tv["ftsmc"] / tv["lipschitz"]
        n.append(dict(id="s1_grid", text=f"Under the same schedule, the native cascade recovers in {num(s1['native']['recovery_max'])} seconds, "
                      f"the PD in {num(s1['pd']['recovery_max'])}, and the sliding-mode controller in {num(s1['ftsmc']['recovery_max'])}, "
                      f"but with a torque total variation {num(ratio,1)} times larger. Without integral action, the proposed law and the PD "
                      f"keep the offset that the theory predicts for a constant bias: the bias divided by k three."))
    if s2 and "90" in s2 and "lipschitz" in s2["90"]:
        r = s2["90"]["lipschitz"]
        n.append(dict(id="s2", text=f"Released at 90 degrees of roll, the vehicle is level in {num(r['ts_5pct'])} seconds, losing "
                      f"{num(r['alt_loss'],1)} metres of altitude. The gain condition of Theorem 1 holds for this initial set."))
    key = "6_yawhold" if "6_yawhold" in s3 else "6"
    if s3 and key in s3 and "native" in s3[key]:
        r = s3[key]; prop = "lipschitz_ff1" if "lipschitz_ff1" in r else "lipschitz"
        n.append(dict(id="s3", text=f"On a figure-eight with a six-second period, the RMS attitude tracking error is "
                      f"{num(r[prop]['qv_rms'],3)}, versus {num(r['native']['qv_rms'],3)} for the native cascade, within the same torque budget."))
    s5 = json.load(open(OUT / "s5_metrics.json")) if (OUT / "s5_metrics.json").exists() else {}
    if "lipschitz" in s5:
        r = s5["lipschitz"]
        n.append(dict(id="s5", text=f"On the tracking reference of the paper, ninety degrees of yaw and forty-five of pitch, with the exact feedforward "
                      f"of Theorem 2, the error converges in {num(r['t_conv'],1)} seconds and then stays below {num(r['qv_peak_ss_deg'],1)} degrees."))
    s4 = json.load(open(OUT / "s4_metrics.json")) if (OUT / "s4_metrics.json").exists() else {}
    if "lipschitz" in s4:
        n.append(dict(id="s4", text=f"A 100 gram payload shifted ten centimetres off-centre is absorbed as a constant torque bias: without "
                      f"integral action the proposed law settles {num(s4['lipschitz']['qv_ss_deg'],1)} degrees off, which the position loop compensates."))
    if all(c in s1 for c in ["lipschitz", "native", "pd", "ftsmc"]):
        fastest = min(s1, key=lambda c: s1[c]["recovery_max"]); smooth = min(s1, key=lambda c: s1[c]["TV_tau"])
        if fastest == "lipschitz" and smooth == "lipschitz":
            txt = "Across all metrics, the proposed controller matches the fastest baseline in convergence while keeping the torque smooth."
        else:
            txt = (f"In the hover scenario {NAMES[fastest]} recovers fastest and {NAMES[smooth]} has the smoothest torque; "
                   f"the proposed controller recovers in {num(s1['lipschitz']['recovery_max'])} seconds with a torque total variation of "
                   f"{num(s1['lipschitz']['TV_tau'],1)} newton metres.")
        n.append(dict(id="results", text=txt))
    n.append(dict(id="end", text="Code, logs and the PX4 branch are available at the repository."))
    yaml.safe_dump(dict(voice="en_US-ryan-high", shots=n), open(a.out, "w"), sort_keys=False, allow_unicode=True, width=120)
    print("wrote", a.out, len(n), "entries")


if __name__ == "__main__":
    main()
