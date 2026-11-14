#!/usr/bin/env python3
"""Markdown versions of the metric tables for report.md (same numbers as the LaTeX tables).

Usage: python3 analysis/report_tables.py  -> analysis/out/report_tables.md
"""
import json, sys
from pathlib import Path

import numpy as np

sys.path.insert(0, str(Path(__file__).resolve().parent))
from metrics_common import METRIC_LABELS, CONTROLLER_LABELS

ROOT = Path(__file__).resolve().parents[1]
OUT = ROOT / "analysis" / "out"
MD_LABELS = {k: v[0].replace("$", "").replace("\\|", "|").replace("\\,", " ").replace("\\%", "%").replace("\\max", "max").replace("_{L_1}", "_L1")
             .replace("_{L_2}^2", "_L2^2").replace("\\tilde\\Omega", "Ω~").replace("\\Omega", "Ω").replace("\\tau", "τ").replace("\\dot", "d/dt ")
             .replace("\\circ", "°").replace("\\delta", "δ").replace("\\rho", "ρ").replace("^2", "²").replace("{", "").replace("}", "")
             for k, v in METRIC_LABELS.items()}
MD_LABELS.update({"ts_abs005": "t_s (|q_e| < 0.05) [s]", "rho": "ρ = |Ω(0)| [rad/s]", "delta_q0e": "δ = q0e(0)", "qv_rms": "|q_e| RMS",
                  "qv_ss": "|q_e| steady (payload on)", "qv_peak_deg": "peak error [deg]"})
ORDER = ["lipschitz", "lipschitz_ff1", "lipschitz_ff0", "lipschitz_half", "native", "pd", "ftsmc", "ftsmc_bl"]


def md_table(rows, metrics, title):
    ctrls = [c for c in ORDER if c in rows]
    lab = {**CONTROLLER_LABELS, "lipschitz_ff1": "Proposed (dΩ_d = 0)", "lipschitz_ff0": "Proposed (Ω_d = dΩ_d = 0)", "lipschitz_half": "Proposed (A = π/4)"}
    lines = [f"**{title}**", "", "| Metric | " + " | ".join(lab[c] for c in ctrls) + " |", "|---|" + "---|" * len(ctrls)]
    for m in metrics:
        fmt = METRIC_LABELS.get(m, ("", "{:.3f}", "min"))[1]
        vals = [rows[c].get(m, float("nan")) for c in ctrls]
        finite = [v for v in vals if isinstance(v, (int, float)) and v == v]
        best = min(finite) if finite and METRIC_LABELS.get(m, ("", "", "min"))[2] == "min" else None
        cells = [("**" + fmt.format(v) + "**") if (best is not None and v == best) else (fmt.format(v) if v == v else "--") for v in vals]
        lines.append(f"| {MD_LABELS.get(m, m)} | " + " | ".join(cells) + " |")
    return "\n".join(lines) + "\n"


def main():
    out = []
    if (OUT / "s1_metrics.json").exists():
        s1 = json.load(open(OUT / "s1_metrics.json"))
        out.append(md_table(s1, ["qv_peak", "qv_peak_deg", "qv_L1", "qv_L2sq", "ITAE", "recovery_mean", "recovery_max", "w_max", "w_L2sq", "qv_final",
                                 "tau_max", "tau_L1", "tau_L2sq", "TV_tau", "taudot_max", "pos_rmse", "pos_max", "sat_frac"],
                            f"S1: hover under the disturbance schedule (20 s window), log rate {np.mean([r['rate_hz'] for r in s1.values()]):.0f} Hz"))
    if (OUT / "s2_metrics.json").exists():
        s2 = json.load(open(OUT / "s2_metrics.json"))
        for ang in sorted(s2, key=int):
            out.append(md_table(s2[ang], ["delta_q0e", "rho", "ts_5pct", "ts_abs005", "qv_L1", "ITAE", "w_max", "w_L2sq", "qv_final", "tau_max", "tau_L1",
                                          "tau_L2sq", "TV_tau", "taudot_max", "alt_loss", "sat_frac"], f"S2: recovery from {ang}° roll"))
    if (OUT / "s3_metrics.json").exists():
        s3 = json.load(open(OUT / "s3_metrics.json"))
        for key in sorted(s3, key=lambda k: (-int(k.split("_")[0]), k)):
            per = key.split("_")[0]; yawtxt = "yaw held" if "yawhold" in key else "yaw along the velocity heading, rate-limited to 60°/s"
            out.append(md_table(s3[key], ["qv_rms", "qv_peak", "qv_L1", "qv_L2sq", "w_max", "tau_max", "tau_L1", "tau_L2sq", "TV_tau", "taudot_max", "pos_rmse", "pos_max", "sat_frac"],
                                f"S3: figure-eight 4 m x 2 m, period {per} s, {yawtxt}"))
    if (OUT / "s1_wind_metrics.json").exists():
        sw = json.load(open(OUT / "s1_wind_metrics.json"))
        out.append(md_table(sw, ["qv_peak", "qv_L1", "qv_L2sq", "w_max", "tau_max", "tau_L1", "TV_tau", "taudot_max", "pos_rmse", "pos_max", "sat_frac"],
                            "Wind run: hover in the WindEffects world (non-deterministic, one run per controller)"))
    if (OUT / "s4_metrics.json").exists():
        s4 = json.load(open(OUT / "s4_metrics.json"))
        out.append(md_table(s4, ["qv_peak", "qv_ss", "qv_L1", "ITAE", "recovery_mean", "recovery_max", "w_max", "tau_max", "tau_L1", "TV_tau", "taudot_max", "pos_rmse", "pos_max", "sat_frac"],
                            "S4: 100 g payload 10 cm off-centre (attach 3 s, detach 13 s)"))
    if (OUT / "s5_metrics.json").exists():
        s5 = json.load(open(OUT / "s5_metrics.json"))
        MD_LABELS.update({"qv_rms_ss": "|q_e| RMS, t ≥ 2 s", "qv_peak_ss": "|q_e| max, t ≥ 2 s", "qv_peak_ss_deg": "max error, t ≥ 2 s [deg]",
                          "t_conv": "t_conv [s]", "wt_rms_ss": "|Ω~| RMS, t ≥ 2 s [rad/s]"})
        for k in ("qv_rms_ss", "qv_peak_ss", "qv_rms"):
            METRIC_LABELS[k] = ("", "{:.4f}", "min")
        METRIC_LABELS["qv_peak_ss_deg"] = ("", "{:.1f}", "min"); METRIC_LABELS["t_conv"] = ("", "{:.2f}", "none"); METRIC_LABELS["wt_rms_ss"] = ("", "{:.3f}", "min")
        out.append(md_table(s5, ["qv_rms_ss", "qv_peak_ss", "qv_peak_ss_deg", "t_conv", "qv_rms", "qv_peak", "wt_rms_ss", "tau_max", "tau_L1", "TV_tau", "taudot_max", "sat_frac"],
                            "S5: analytic tracking reference of the paper (yaw ±90°, pitch ±45°, ω = 1.6 rad/s), 3 periods"))
    (OUT / "report_tables.md").write_text("\n".join(out))
    print("wrote", OUT / "report_tables.md")


if __name__ == "__main__":
    main()
