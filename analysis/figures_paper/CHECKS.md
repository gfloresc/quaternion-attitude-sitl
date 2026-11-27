# Checks of Section VI against the logs and the configuration

Figures: `python3 analysis/figures_paper.py --compact` (same arrays as the report, nothing re-flown).
Fonts: `newtxtext` + `newtxmath` (installed in `~/texmf` from the TeX Live 2021 archive; `tlmgr` refused).
Each PDF has a CSV with the plotted curves (columns `panel, curve, t, y`).

## Figures

| File | Size [in] | Content |
|---|---|---|
| `fig5_sitl_tracking.pdf` | 7.16 x 3.90 | as specified |
| `fig6_sitl_recovery.pdf` | 7.16 x 3.60 | as specified |
| `fig7_sitl_torque_zoom.pdf` | 3.50 x 3.40 | as specified |
| `fig5_sitl_tracking_compact.pdf` | 7.16 x 2.00 | (a) four controllers, (b) feedforward variants and ideal rigid body |
| `fig6_sitl_recovery_compact.pdf` | 3.50 x 2.60 | (a) error norm, (b) rate norm |
| `fig7_sitl_torque_zoom_compact.pdf` | 3.50 x 1.90 | (a) proposed, (b) QFTSMC |

One change with respect to the instructions: `Ideal rigid body` is a thin solid gray line in Figs. 5 and 6
(it was dashed blue in Fig. 6, the same as PX4 native, and dotted black in Fig. 5, the same as QFTSMC).
In Fig. 6(c), `tau_1 ideal` is dotted black.

## Checks

| # | Statement | Result |
|---|---|---|
| 1 | 240 Hz; 2 kg; J = diag(0.0217, 0.0217, 0.040) | OK. Measured rate 239.5 to 243.8 Hz per run. Base link 2.0 kg with that inertia; the four rotors add 0.064 kg (2.064 kg in total). |
| 2 | Saturation 1.3 N m (roll, pitch), 0.19 N m (yaw), three custom laws | OK (`MC_QL/QPD/QSM_TAU_MAX = 1.3`, `MC_QA_TAU_MAX_Y = 0.19`). |
| 3 | Gains; beta_q = 0.055, beta_w = 0.206, lambda = 0.0137 | OK (0.0550, 0.2055, 0.01374). |
| 4 | S5 initial state, three periods, altitude loop, native fed with Q_d | OK. First logged sample: error 0.013, rate error 3.51 rad/s (exact value at t = 0: 3.55). Duration 11.78 s = 3 periods. |
| 5 | S2: delta = 0.70 / 0.50 / 0.26, rho <= 0.25, bound (59) <= 0.2 | delta 0.704 / 0.500 / 0.258 and rho 0.22 / 0.25 / 0.17 rad/s: OK. **Loose:** for these initial conditions (59) asks only k3 > 0.004; the value 0.2 is the one of the native run at 150 deg (rho = 1.76 rad/s). |
| 6 | S1: bias and pulses up to 0.6 N m in roll; offset = bias norm / k3 | OK. Bias (0.030, -0.0225, 0.015) N m, norm 0.0404, so 0.0202; measured offset 0.0173 to 0.0176. Largest roll pulse 0.60 N m over the bias. |
| 7 | Table IV | All 52 values agree with the metrics, with one rounding: tracking RMS of the proposed law is 0.02751, which rounds to **0.028** (table and text say 0.027). |
| 8 | Video narration against Table IV | Two differences. S2: the video says 0.91 s at 90 deg (camera re-run); Table IV says 0.86 s, and 0.91 s is the QFTSMC value there. S5: the video says 0.028 (see 7). The figure-eight value in the video (0.054) is also from a re-run; the text says 0.053. S1 agrees (6.8 deg, 0.18 s, 0.24 s, 16 times). **Fixed:** the narration now quotes the tables (0.86 s, 0.053); 0.028 matches the corrected Table IV. |

## Other statements checked

- **Sec. VI-C, "settling times of 0.86 s and 1.00 s":** mismatch. With the criterion of Table IV (5 % of the
  initial error) the ideal rigid body settles in 1.10 s. The value 1.00 s is for the absolute threshold 0.05,
  for which SITL gives 0.81 s. Use 0.86 and 1.10, or 0.81 and 1.00.
- "fastest of the three at every angle, with the lowest peak rate": OK.
- Native cascade 0.65 to 0.80 s with 1.8 to 2.7 N m: OK.
- Saturation active for less than 3 % of the samples in the recoveries: OK (0.8 / 2.2 / 2.8 %).
- Feedforward: 0.070 without the derivative of Omega_d, 0.013 at half amplitude, QFTSMC 13 times the total variation and 32 % saturated: OK.
- Figure-eight 0.053 against 0.109; payload tilt 5.4 deg: OK.
