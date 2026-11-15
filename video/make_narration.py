#!/usr/bin/env python3
"""Generate video/narration.yaml from the metrics JSONs: every number in the narration comes
from the tables (regenerate after any re-run).  Comparative sentences are only emitted when
the data supports them; otherwise a neutral sentence states what the data says.

Usage: python3 video/make_narration.py [--out video/narration.yaml]
"""
import argparse, json
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "analysis" / "out"


def num(x, nd=2):
    return f"{x:.{nd}f}"


def load(name):
    f = OUT / f"{name}_metrics.json"
    return json.load(open(f)) if f.exists() else {}


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--out", default=str(ROOT / "video/narration.yaml")); a = ap.parse_args()
    s1, s2, s3, s5 = (load(k) for k in ("s1", "s2", "s3", "s5"))
    n = []
    n.append(dict(id="title", text="This video presents a Lipschitz quaternion attitude controller, and its validation in PX4 "
                  "software in the loop, on the x500 quadrotor."))
    n.append(dict(id="formula", text="The control torque is a static, Lipschitz-continuous feedback of the quaternion and rate errors. "
                  "No observer, no integrator, no switching. The theorem gives semi-global exponential stability, with explicit gain conditions."))
    n.append(dict(id="card_setup", text="First, the setup. The controller is tested in PX4 software in the loop, on the x500 quadrotor, in Gazebo."))
    n.append(dict(id="setup", text="Ours is an attitude controller. So, to evaluate it, we keep the default position controller of PX4, "
                  "unchanged, and we replace only its attitude and rate loops."))
    n.append(dict(id="card_s1", text="First experiment: disturbance rejection. The vehicle hovers, while we apply torque pulses to its body, "
                  "of up to 0.6 newton metres, half of its roll authority."))
    if "lipschitz" in s1:
        r = s1["lipschitz"]
        n.append(dict(id="s1_proposed", text=f"With the proposed controller, the attitude error peaks at "
                      f"{num(r['qv_peak_deg'], 1)} degrees, and is recovered in {num(r['recovery_max'])} seconds. The torque command stays smooth."))
    if "lipschitz" in s1 and "ftsmc" in s1:
        p, q = s1["lipschitz"], s1["ftsmc"]
        if p["recovery_max"] < q["recovery_max"] and p["TV_tau"] < q["TV_tau"]:
            txt = (f"Against a sliding-mode controller, under the same pulses, the proposed law recovers in {num(p['recovery_max'])} seconds "
                   f"instead of {num(q['recovery_max'])}, and its torque varies {num(q['TV_tau'] / p['TV_tau'], 0)} times less.")
        else:
            txt = (f"Under the same pulses, the proposed law recovers in {num(p['recovery_max'])} seconds and the sliding-mode controller in "
                   f"{num(q['recovery_max'])}; their torque variations are {num(p['TV_tau'], 0)} and {num(q['TV_tau'], 0)} newton metres.")
        n.append(dict(id="s1_compare", text=txt))
    if "90" in s2 and "lipschitz" in s2["90"]:
        r = load("s2_cam").get("90", {}).get("lipschitz", s2["90"]["lipschitz"])   # the run shown in the video (same scenario)
        n.append(dict(id="card_s2", text="Second experiment: large-angle recovery. The vehicle is tilted to 90, 120 and 150 degrees of roll. "
                      "Then our controller takes over, and must bring it back to level."))
        n.append(dict(id="s2", text=f"Released at 90 degrees of roll, the vehicle is level in {num(r['ts_5pct'])} seconds, losing "
                      f"{num(r['alt_loss'], 1)} metres of altitude. The gain condition of Theorem 1 holds for this initial set."))
    if all(c in s5 for c in ("lipschitz", "pd", "native", "ftsmc")):
        p, pd, nat, sm = (s5[c] for c in ("lipschitz", "pd", "native", "ftsmc"))
        n.append(dict(id="card_s5", text="Third experiment: attitude tracking. The vehicle follows the tracking reference of the paper, "
                      "90 degrees of yaw and 45 of pitch, with exact feedforward. We compare four attitude controllers."))
        txt = (f"The proposed law converges in "
               f"{num(p['t_conv'], 1)} seconds, to an error of {num(p['qv_rms_ss'], 3)}.")
        if pd["qv_rms_ss"] > p["qv_rms_ss"] and nat["qv_rms_ss"] > 5 * p["qv_rms_ss"]:
            txt += f" The PD stays at {num(pd['qv_rms_ss'], 3)}, and the native cascade does not follow."
        if sm["qv_rms_ss"] < p["qv_rms_ss"]:
            txt += f" The sliding mode gets closer, with {num(sm['TV_tau'] / p['TV_tau'], 0)} times more torque variation."
        n.append(dict(id="s5_compare", text=txt))
    top = load("s3_top").get("6_yawhold", {})
    key = "6_yawhold" if "6_yawhold" in s3 else "6"
    if key in s3 and "native" in s3[key]:
        r = s3[key]; prop = "lipschitz_ff1" if "lipschitz_ff1" in r else "lipschitz"
        e = top.get(prop, r[prop])["qv_rms"]     # the run shown in the video (same scenario, fixed camera)
        n.append(dict(id="card_s3", text="Fourth experiment: a figure-eight trajectory. Here, the default position controller of PX4 "
                      "generates the attitude reference, and our controller tracks it."))
        txt = f"The vehicle follows the figure-eight, with an attitude tracking error of {num(e, 3)}"
        txt += ", half that of the native cascade, within the same torque limit." if e < 0.55 * r["native"]["qv_rms"] else "."
        n.append(dict(id="s3", text=txt))
    s6 = load("s6")
    if "lipschitz_ff1" in s6:
        n.append(dict(id="card_s6", text="Last experiment: a suspended load. The vehicle carries 200 grams on a cable, and moves two metres "
                      "and back, which makes the load swing."))
        txt = f"While the load swings, the attitude error stays below {num(s6['lipschitz_ff1']['qv_peak_deg'], 1)} degrees"
        txt += ", about half that of the native cascade." if "native" in s6 and s6["lipschitz_ff1"]["qv_peak"] < 0.6 * s6["native"]["qv_peak"] else "."
        n.append(dict(id="s6", text=txt))
    n.append(dict(id="end", text="The code, the flight logs and the PX4 branch are available online. Thanks for watching."))
    yaml.safe_dump(dict(voice="af_heart", shots=n), open(a.out, "w"), sort_keys=False, allow_unicode=True, width=120)
    print("wrote", a.out, len(n), "entries")


if __name__ == "__main__":
    main()
