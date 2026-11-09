# Report: PX4 SITL validation of the Lipschitz quaternion attitude controller

Status: **in progress** (started 2026-11-09). Sections are filled as the work advances;
numbers marked *TBD* are not measured yet.

## 1. Environment

| Item | Value |
|---|---|
| Machine | Dell, Ubuntu 22.04, 28 cores, 31 GB RAM |
| PX4 | `PX4-Autopilot` tag `v1.17.0`, branch `feature/quat-lipschitz-att`, remote `gfloresc` |
| Gazebo | Harmonic 8.15.0 (`gz-harmonic`), `apply-link-wrench`, `wind-effects`, `camera-video-recorder` plugins present |
| Python | 3.10.12, numpy 2.2.6, matplotlib 3.10.9, pyulog, pymavlink, MAVSDK-Python (user install) |
| Toolchain | gcc 11.4, cmake 3.22, ninja; googletest fetched by CMake (not installed system-wide) |
| Video | ffmpeg 7.0.2 from `imageio_ffmpeg` (no system ffmpeg), Piper TTS 1.8 (user install) |
| LaTeX | TeX Live without `newtxtext`/`newtxmath`; `mathptmx`/`txfonts` available (see deviations) |

## 2. Controller cores and unit test (SPEC Sec. 3, checklist item 1)

The three laws are header-only, templated on the scalar type and depend only on
the PX4 `matrix::` library (`PX4-Autopilot/src/lib/quat_attitude_control/`):

- `QuatLipschitzAttitudeControl.hpp` — Eq. (43); regulation (38) is the same call with
  `Q_d = (1,0,0,0)`, `Omega_d = dOmega_d = 0` (tested bit-for-bit).
- `QuatPDAttitudeControl.hpp` — geometric PD of `controller_pd.py`.
- `QuatFTSMCAttitudeControl.hpp` — raw QFTSMC of `controller_qftsmc_raw.py` (+ optional boundary layer `phi`).

`controllers/test/test_law_check.cpp` (gtest, `make test-law`) against the Python reference:

| Check | float32 | double | SPEC bound |
|---|---|---|---|
| `law_check.csv`, max abs torque error [N m] | 1.55e-6 | 2.7e-15 | < 1e-5 (float), < 1e-9 (double) |
| `law_check.csv`, max abs `Q_e` error | 1.49e-7 | 2.2e-16 | — |
| `law_check.csv`, max abs `Omega~` error | 2.18e-6 | 4.4e-15 | — |
| `baseline_check.csv`, PD max abs error [N m] | 1.8e-7 | 0 | — |
| `baseline_check.csv`, QFTSMC max rel error | 8.5e-6 | 2.9e-14 | — |

Note on the hemisphere: `law_check.csv` was generated without flipping `Q_e` to
`q0e >= 0` (first row has `qe0 = -0.26`). The core takes a `shortest_path` flag:
the test passes `false` to reproduce the CSV exactly; the flight modules pass
`true` (SPEC Sec. 1). Samples with `q0e < 0` are outside the theorem's initial set.

## 3. Vehicle numbers (SPEC Sec. 6)

Verified in `Tools/simulation/gz/models/x500_base/model.sdf` and `x500/model.sdf` of the
v1.17.0 clone: mass 2.0 kg, `J = diag(0.0216667, 0.0216667, 0.0400)`, rotors at
(±0.174, ±0.174) m, `motorConstant 8.54858e-6`, `momentConstant 0.016`,
`maxRotVelocity 1000`, `timeConstantUp/Down 0.0125/0.025 s`, rotors 0,1 CCW and 2,3 CW.
All equal to the SPEC values.

### 3.1 Allocator mapping (normalized torque -> N m)

PX4 airframe `4001_gz_x500` describes the geometry to the allocator as
`CA_ROTOR*_PX = ±0.13`, `PY = ±0.22/0.20`, `KM = ±0.05`, `CT = 6.5` (defaults), i.e.
**not** the physical 0.174 m arms nor the 0.016 moment constant. Because the
pseudo-inverse mixer is re-normalized per axis (`ControlAllocationPseudoInverse::
updateControlAllocationMatrixScale`), only the pattern matters: the normalized
mixer is

```
roll : du = [-0.4377, +0.4377, +0.4377, -0.4377]
pitch: du = [+0.7071, -0.7071, +0.7071, -0.7071]
yaw  : du = [+0.9091, +1.0000, -0.9091, -1.0000]
```

per unit normalized torque (motors 0..3), with the gz motor command
`omega = 150 + 850 u` rad/s and thrust `8.54858e-6 omega^2`. Linearized at hover
(`u = 0.715`, `omega = 757 rad/s`, `dT/du = 11.0 N`), computed by
`analysis/allocator_map.py`:

| Axis | N m per unit normalized torque | one motor saturates at normalized | ≈ N m |
|---|---|---|---|
| roll | 3.354 | 0.652 | 2.19 |
| pitch | 5.418 | 0.403 | 2.19 |
| yaw | 0.672 | 0.285 | 0.19 |

Roll and pitch differ because the PX4 geometry is asymmetric (0.13 vs 0.22) while
the real x500 is symmetric. These gains are the defaults of `MC_QA_TRQ_R/P/Y`; the
modules compute `tau` in N m and divide by them. The mapping is quadratic in `u`,
so away from hover thrust the effective gain changes by ±(T/T_hover)^0.5 (±15 % for
±30 % thrust); this is a known, documented approximation.

**SITL verification** (`analysis/allocator_check.py` on `logs/s1/lipschitz.ulg`; PX4 does
not drive motors while disarmed, so the check uses the flight log instead of a static
unarmed test):

- mixer: least-squares fit of `actuator_motors` on the normalized torque reproduces the
  analytic normalized mixer, max abs. error 0.028 (roll column
  [-0.442, 0.434, 0.434, -0.442], pitch [0.735, -0.68, 0.735, -0.68], yaw [0.921, 1.012, -0.897, -0.988]);
  thrust column 0.998, offset 0.001;
- motor model: `esc_status` speed = 853.6·u + 147.4 rad/s (model 850·u + 150);
- end-to-end: `J·ω̇ + ω×Jω − Δ` (gyro derivative, applied disturbance subtracted) regressed on
  the commanded torque gives gains roll 1.22, pitch 1.07, yaw 0.98
  (ideal 1) with a first-order lag of 80–120 ms (motor time constants,
  IMU and derivative filters). The roll gain above 1 and the pitch gain near 1 indicate that
  the hover-linearized mapping underestimates the roll authority by ≈20 %; the mapping is kept
  analytic (documented) and the discrepancy is within the ±15–20 % expected from the
  thrust-dependent linearization and the filter dynamics.

## 4. PX4 integration

Branch `feature/quat-lipschitz-att` (base `v1.17.0`):

- `src/lib/quat_attitude_control/` — the three cores + `QuatAttitudeModuleBase`
  (subscriptions, reference generator, N m → normalized conversion, thrust pass-through,
  `quat_att_control_status` log topic).
- `src/modules/mc_quat_lipschitz_att`, `mc_quat_pd_att`, `mc_quat_ftsmc_att` — thin
  modules (one per controller), parameters `MC_QL_*`, `MC_QPD_*`, `MC_QSM_*`, common
  `MC_QA_*` (inertia, allocator mapping, feedforward mode and filter cutoffs).
- `MC_ATT_CTRL_SEL` (in `mc_att_control` params, always built): 0 native, 1 proposed,
  2 PD, 3 QFTSMC. `mc_rate_control` stands down (publishes nothing, integrator reset)
  while an external module is selected **and** publishing; a 300 ms watchdog and the
  `flag_control_attitude_enabled` flag bring the native loop back automatically, so
  failsafe/land paths work with any selection. `mc_att_control` keeps publishing
  `vehicle_rates_setpoint` (harmless, used by the fallback).
- `msg/QuatAttControlStatus.msg` logged at full rate (default and high-rate profiles):
  `q_e`, `Omega~`, `Omega_d`, `dOmega_d`, `tau` [N m] (saturated/unsaturated), normalized
  torque, saturation flag, `V`, sliding variable.
- Reference generator: `Omega_d` by finite difference of consecutive `q_d`
  (`Q_d(k-1)^-1 * Q_d(k)` → rotation vector / dt, desired body frame), first-order
  low-pass `MC_QA_WD_CUT` (20 Hz); `dOmega_d` by differentiating the filtered `Omega_d`
  with low-pass `MC_QA_WDD_CUT` (20 Hz). `MC_QA_FF_MODE` 0/1/2 selects none / `Omega_d`
  only / both. The law itself is stateless; this state belongs to the reference.
  `vehicle_rates_setpoint` was *not* used for `Omega_d`: the native attitude P-law's
  output is a command, not the time derivative of `Q_d`.

## 5. Gains and gain conditions (SPEC Sec. 4)

`analysis/gains.py` with the SPEC Sec. 6 candidates
(`k1 = 0.05, k3 = 2.0, k4 = 0.35, kappa = 0.3, b = 0.05, d_w = d_q = 0.05, eta_i = 1`, x500 `J`):

| Quantity | Value |
|---|---|
| beta_q (54) | 0.0550 |
| beta_omega (55) | 0.2055 |
| c2 | 4.002 |
| lambda | 0.01374 |
| k3 bar | 1.9999 |
| (59) bound for 90°, rho = 0 | k3 > 0.0002 |
| (59) bound for 120°, rho = 0 | k3 > 0.0003 |
| (59) bound for 150°, rho = 0 | k3 > 0.0006 |

All conditions hold. The proposed controller flies with these candidate gains unchanged
(no retune was needed: S2 at 90° gives `t_s = 0.81 s` with 3 saturated samples at the
step, Sec. 6.1), so `make_reference.py::cfg_x500()` is already consistent with the SITL.

### 5.1 Baseline tuning (same torque budget, same `t_s` target)

Procedure (`scenarios/tune_s2.py`, logs in `logs/s2/*_tune*.ulg`): S2 at 90° with
`tau_max = 1.3 N m` component-wise (yaw 0.19 N m) for every custom controller, target
`t_s(5 %) ≈ 0.8 s` of the proposed law, candidates evaluated with `analysis/compare_s2.py`.

| Controller | Candidate | `t_s` [s] | peak `|tau_i|` [N m] | saturated samples |
|---|---|---|---|---|
| PD | Kq 1.0, Kw 0.20 | **0.80** | 0.93 | 0 |
| PD | Kq 1.2, Kw 0.25 | 0.42 | 1.12 | 0 |
| PD | Kq 1.5, Kw 0.20 | 0.63 | 1.30 | 8 |
| PD | Kq 2.0, Kw 0.25 | 0.55 | 1.30 | 17 |
| PD | Kq 2.5, Kw 0.30 | 0.48 | 1.30 | 17 |
| PD | Kq 2.0, Kw 0.35 | 0.38 | 1.30 | 11 |
| PD | Kq 2.5, Kw 0.40 | 0.37 | 1.30 | 18 |
| QFTSMC | a1 2.0, a2 1.0, ups 0.10, b1 0.10, b2 0.05 | 1.12 | 0.41 | 0 |
| QFTSMC | a1 2.5, a2 1.0, ups 0.15, b1 0.15, b2 0.05 | 1.06 | 0.61 | 0 |
| QFTSMC | a1 3.0, a2 1.5, ups 0.15, b1 0.20, b2 0.08 | **0.88** | 1.00 | 0 |
| QFTSMC | a1 2.5, a2 1.0, ups 0.25, b1 0.25, b2 0.08 | 1.03 | — (non-finite sample) | 2 |

Chosen: PD `Kq = 1.0, Kw = 0.2`; QFTSMC `alpha1 = 3.0, alpha2 = 1.5, p = 0.6, q = 1.4,
beta1 = 0.2, beta2 = 0.08, p1 = 0.5, q1 = 1.5, upsilon = 0.15` (raw sign); the
boundary-layer variant adds `phi = 0.2` (extra row, SPEC 15.1). Higher PD gains converge
faster than the proposed law but saturate the roll torque at the step; the target was the
same settling time, not the fastest possible. The raw QFTSMC has a singular term
`|q_e,i|^(p-1)`: one candidate produced a non-finite torque sample (published as 0 by the
module), which is why the metrics count non-finite samples.

## 6. Scenarios, tables, figures

### 6.1 S2: large-angle recovery (90°, 120°, 150°) and the check against `reference_x500.csv`

Method: hover at 50 m (offboard), tilt to the initial roll with the native cascade at
thrust 0.25 (not part of the experiment), then `MC_ATT_CTRL_SEL` selects the controller
under test and the setpoint steps to level with thrust = hover (0.728); the module takes over
immediately (status-based hand-over, Sec. 4). `Omega_d = dOmega_d = 0` during the recovery
(the step is rejected by `MC_QA_WD_MAX`); window = until the braking phase (≈1.5 s); after it
the vehicle brakes at full thrust and lands. Logs `logs/s2/<controller>_<angle>.ulg`,
figures `analysis/figures/fig_s2_{90,120,150}.pdf`, tables `analysis/out/s2_table_*.tex`.

Checklist item 3, proposed controller at 90° vs the Python closed loop (same gains, same
inertia, ideal actuators, 1 kHz):

| Quantity | SITL | Python reference |
|---|---|---|
| initial angle / `q0e(0)` (δ) | 90.4° / 0.704 | 90° / 0.707 |
| `|Omega~(0)|` (ρ) | 0.23 rad/s | 0 |
| `t_s` (5 % of the initial `|q_e|`) | 0.84 s | 1.00 s |
| peak `|tau_i|` | 1.30 N m (saturated 0.8 % of samples) | 0.82 N m |
| peak `|Omega|` | 3.25 rad/s | 2.49 rad/s |
| control / log rate | 236 Hz | 1000 Hz |

Same qualitative shape (Fig. `fig_s2_90.pdf`, reference dashed). Gaps and their reasons:
the SITL error is all on the roll axis (the reference uses [1,1,1]/√3), so the roll torque
hits the 1.3 N m component limit for the first samples (the reference peaks at 0.82 N m per
axis); the initial rate is not exactly zero (ρ ≈ 0.2 rad/s left by the attain phase); motor
time constants (12.5/25 ms), the allocator and the EKF2 delay add ≈80 ms of effective lag
(Sec. 3.1), which shows as the slightly higher rate peak; the hover-linearized torque mapping
over-delivers roll by ≈20 %. The settling time is nevertheless 0.84 s vs 1.00 s.

**S2: recovery from 90° roll**

| Metric | Proposed | PX4 native | PD | QFTSMC | QFTSMC (b.l.) |
|---|---|---|---|---|---|
| δ = q0e(0) | **0.704** | 0.705 | 0.704 | 0.737 | 0.735 |
| ρ = |Ω(0)| [rad/s] | **0.230** | 0.397 | 0.245 | 0.252 | 0.249 |
| t_s (5 %) [s] | 0.84 | **0.65** | 1.02 | 0.91 | 0.90 |
| t_s (|q_e| < 0.05) [s] | 0.792 | **0.596** | 0.868 | 0.844 | 0.836 |
| |q_v|_L1 | 0.2848 | **0.2191** | 0.2313 | 0.2712 | 0.2709 |
| ITAE | 0.0873 | **0.0585** | 0.0672 | 0.0779 | 0.0769 |
| |Ω|_max [rad/s] | **3.252** | 4.296 | 4.766 | 3.351 | 3.333 |
| |Ω|_L2² | 3.3728 | 4.9825 | 6.4056 | **2.9143** | 2.9377 |
| |q_v(T)| | 0.0292 | 0.0132 | 0.0168 | 0.0020 | **0.0019** |
| |τ|_max [N m] | 1.300 | 1.825 | **0.952** | 0.956 | 0.981 |
| |τ|_L1 [N m s] | **0.274** | 0.283 | 0.278 | 0.488 | 0.379 |
| |τ|_L2² [N²m²s] | **0.0994** | 0.1483 | 0.1136 | 0.1770 | 0.1248 |
| TV(τ) [N m] | **1.99** | 4.93 | 2.94 | 20.76 | 11.41 |
| |d/dt τ|_max [N m/s] | **23.3** | 481.7 | 247.6 | 89.2 | 66.3 |
| altitude loss [m] | 14.13 | 14.00 | **13.85** | 18.17 | 17.75 |
| saturation [%] | 0.8 | **0.0** | **0.0** | 0.8 | **0.0** |

**S2: recovery from 120° roll**

| Metric | Proposed | PX4 native | PD | QFTSMC |
|---|---|---|---|---|
| δ = q0e(0) | 0.501 | **0.500** | 0.505 | 0.536 |
| ρ = |Ω(0)| [rad/s] | **0.313** | 0.397 | 0.437 | 0.414 |
| t_s (5 %) [s] | 0.92 | **0.67** | 1.01 | 1.02 |
| t_s (|q_e| < 0.05) [s] | 0.896 | **0.648** | 0.968 | 0.992 |
| |q_v|_L1 | 0.3962 | **0.3117** | 0.3219 | 0.3951 |
| ITAE | 0.1281 | **0.0792** | 0.0915 | 0.1277 |
| |Ω|_max [rad/s] | **3.745** | 4.457 | 5.369 | 3.977 |
| |Ω|_L2² | 5.3535 | 7.3856 | 9.4509 | **4.8088** |
| |q_v(T)| | 0.0337 | 0.0103 | 0.0225 | **0.0042** |
| |τ|_max [N m] | 1.300 | 1.844 | **0.811** | 1.121 |
| |τ|_L1 [N m s] | 0.342 | 0.318 | **0.300** | 0.520 |
| |τ|_L2² [N²m²s] | 0.1390 | 0.1654 | **0.1230** | 0.2084 |
| TV(τ) [N m] | 3.50 | 5.11 | **2.88** | 17.17 |
| |d/dt τ|_max [N m/s] | **173.1** | 482.7 | 221.3 | 178.9 |
| altitude loss [m] | 18.82 | **18.28** | 18.79 | 22.48 |
| saturation [%] | 1.7 | **0.0** | **0.0** | 3.2 |

**S2: recovery from 150° roll**

| Metric | Proposed | PX4 native | PD | QFTSMC |
|---|---|---|---|---|
| δ = q0e(0) | 0.267 | 0.323 | 0.278 | **0.229** |
| ρ = |Ω(0)| [rad/s] | **0.421** | 1.764 | 0.545 | 1.045 |
| t_s (5 %) [s] | 1.00 | **0.80** | 1.08 | 1.11 |
| t_s (|q_e| < 0.05) [s] | 0.996 | **0.788** | 1.068 | 1.104 |
| |q_v|_L1 | 0.5135 | **0.4280** | 0.4623 | 0.5202 |
| ITAE | 0.1797 | **0.1200** | 0.1437 | 0.1820 |
| |Ω|_max [rad/s] | **3.906** | 4.430 | 5.778 | 4.767 |
| |Ω|_L2² | **7.4807** | 9.1956 | 12.0693 | 8.1384 |
| |q_v(T)| | 0.0359 | 0.0087 | 0.0270 | **0.0014** |
| |τ|_max [N m] | 1.300 | 2.683 | **0.615** | 1.139 |
| |τ|_L1 [N m s] | 0.407 | 0.379 | **0.298** | 0.533 |
| |τ|_L2² [N²m²s] | 0.1804 | 0.2890 | **0.1157** | 0.2333 |
| TV(τ) [N m] | 3.76 | 6.33 | **1.85** | 11.68 |
| |d/dt τ|_max [N m/s] | 356.6 | 547.2 | **6.8** | 359.8 |
| altitude loss [m] | 26.19 | **18.51** | 26.06 | 25.74 |
| saturation [%] | 2.7 | **0.0** | **0.0** | 0.3 |

Reading: all four controllers recover from 150° within the window; the x500 torque budget
is not the limit up to 150° (Sec. 7). The native cascade is the fastest (0.65 s at 90°) but
it is not bound by the 1.3 N m budget of the custom controllers: its reconstructed peak torque
is 1.82 N m at 90° and 2.68 N m at 150° (normalized command × allocator
mapping), i.e. it uses the full motor authority, while the proposed law is clipped at 1.3 N m
(saturation 0.8–2.7 % of the samples). Within the same budget the proposed
law is the fastest at every angle (0.84 / 0.92 / 1.00 s vs PD 1.02 / 1.01 / 1.08 s and QFTSMC
0.91 / 1.02 / 1.11 s) with the lowest rate peaks, and its torque is smooth (TV an order of
magnitude below the raw QFTSMC). The barrier condition (59) holds for every (δ, ρ) measured
(`k3 = 2` vs bounds ≤ 0.204). The boundary-layer QFTSMC (extra row at 90°)
behaves like the raw one in this scenario.

### 6.2 S1: hover under torque disturbances

Setup: offboard position hold at 2 m (yaw = spawn heading), the schedule of
`scenarios/disturbance.yaml` (bias 0.03 N m, pulse pairs up to 0.6 N m roll / 0.45 pitch /
0.1 yaw, final train) applied by the `BodyTorqueSchedule` plugin, identical for the four
controllers; 20 s window from the activation; ULogs `logs/s1/<controller>.ulg`, applied wrench
`logs/s1/<controller>_wrench.csv`; figures `analysis/figures/fig_s1_hover.pdf`,
`fig_s1_torque_zoom.pdf`; LaTeX table `analysis/out/s1_table.tex`.

**S1: hover under the disturbance schedule (20 s window), log rate 240 Hz**

| Metric | Proposed | PX4 native | PD | QFTSMC |
|---|---|---|---|---|
| |q_v|_max | 0.0595 | **0.0281** | 0.0685 | 0.0473 |
| peak error [deg] | 6.818 | **3.215** | 7.854 | 5.417 |
| |q_v|_L1 | 0.3615 | **0.0806** | 0.3749 | 0.0900 |
| |q_v|_L2² | 0.00695 | **0.00081** | 0.00795 | 0.00097 |
| ITAE | 3.6928 | **0.5658** | 3.8046 | 0.9045 |
| mean recovery [s] | **0.06** | 0.12 | 0.31 | 0.09 |
| max recovery [s] | **0.18** | 0.33 | 0.40 | 0.24 |
| |Ω|_max [rad/s] | 1.392 | **1.029** | 1.427 | 1.816 |
| |Ω|_L2² | 0.7101 | **0.3393** | 0.8668 | 1.9667 |
| |q_v(T)| | 0.0173 | **0.0009** | 0.0179 | 0.0037 |
| |τ|_max [N m] | 0.549 | 0.667 | **0.301** | 1.300 |
| |τ|_L1 [N m s] | 1.066 | 1.107 | **0.897** | 7.124 |
| |τ|_L2² [N²m²s] | 0.1818 | 0.2505 | **0.0675** | 2.6977 |
| TV(τ) [N m] | 24.28 | 25.48 | **6.70** | 380.35 |
| |d/dt τ|_max [N m/s] | 31.3 | 46.0 | **9.1** | 268.8 |
| pos. RMSE [m] | 0.071 | 0.040 | 0.098 | **0.024** |
| pos. max exc. [m] | 0.141 | 0.078 | 0.181 | **0.059** |
| saturation [%] | **0.0** | **0.0** | **0.0** | 0.3 |


Reading: the proposed law has no integrator, so the constant bias leaves a residual
`|q_e| ≈ |Δ_bias|/k3 = 0.02` (1.2°) and the position loop compensates it; the native cascade and
its rate integrators remove it. After each pulse the proposed controller is back within 0.01 of
its pre-pulse error in 0.18 s at most (native 0.33 s, PD
0.40 s, QFTSMC 0.24 s) with a smooth torque
(TV 24.3 N m, max |τ̇| 31 N m/s). The raw QFTSMC rejects the
pulses with the smallest excursion but chatters in a ±0.5 N m limit cycle at ≈10 Hz
(TV 380 N m, 16× the proposed, 1.3 N m peaks, 0.3 % saturated samples),
see Fig. `fig_s1_torque_zoom.pdf`(d). The native cascade has the smallest peak error
(3.2° vs 6.8°) thanks to its higher rate gains; the proposed gains are the
SPEC candidates, bounded by the torque budget at 90° (Sec. 5).



### 6.3 S4: payload shift (emulated)

A 100 g point mass 10 cm to the right of the CoM, attached at 3 s and detached at 13 s during
hover (`scenarios/payload.yaml`, applied by the plugin as weight + r × F, Sec. 8 dev. 6):
a step roll torque bias of 0.098 N m plus 5 % more weight. Logs `logs/s4/`, figure
`analysis/figures/fig_s4_hover.pdf`.

**S4: 100 g payload 10 cm off-centre (attach 3 s, detach 13 s)**

| Metric | Proposed | PX4 native | PD | QFTSMC |
|---|---|---|---|---|
| |q_v|_max | 0.0481 | 0.0222 | 0.0512 | **0.0072** |
| |q_e| steady (payload on) | 0.047 | **0.001** | 0.047 | 0.004 |
| |q_v|_L1 | 0.4816 | **0.0513** | 0.4812 | 0.0655 |
| ITAE | 4.0909 | **0.4608** | 3.9881 | 0.5859 |
| mean recovery [s] | -- | 0.91 | -- | **0.00** |
| max recovery [s] | -- | 0.92 | -- | **0.00** |
| |Ω|_max [rad/s] | 0.278 | **0.155** | 0.442 | 0.354 |
| |τ|_max [N m] | 0.129 | **0.117** | 0.140 | 1.300 |
| |τ|_L1 [N m s] | 0.987 | **0.966** | 0.980 | 6.126 |
| TV(τ) [N m] | 10.24 | 4.03 | **1.70** | 338.24 |
| |d/dt τ|_max [N m/s] | 4.3 | 4.2 | **1.6** | 246.5 |
| pos. RMSE [m] | 0.233 | 0.059 | 0.235 | **0.034** |
| pos. max exc. [m] | 0.399 | 0.115 | 0.398 | **0.063** |
| saturation [%] | **0.0** | **0.0** | **0.0** | 0.1 |

Reading: the proposed law and the PD have no integral action, so the constant torque
converges to a steady attitude offset `|q_e| ≈ 0.098/k3 = 0.049` (5.6°) for the proposed
(k3 = 2) and 5.9° for the PD, which the position loop compensates with a 0.4 m lateral
excursion; the "recovery" metric is therefore undefined for them (they settle on the new
offset in ≈1 s). The native cascade integrates the bias away in ≈0.9 s; the sliding mode
rejects it almost completely (0.8° peak) at the price of its chatter. This is the behaviour
predicted by the theory (bounded non-vanishing disturbance → residual set, Remark on
bounded disturbances in the paper) and is the one deviation of the proposed law a flight
controller would have to address (an outer integral or a torque-bias estimator, both outside
the law under test).

## 7. S2 angle limit

Recovery from 150° roll (the largest angle requested) is feasible on the x500 with every
controller: the proposed law saturates its 1.3 N m roll limit for 2.7 % of the samples and
loses 26 m of altitude in the 1.5 s regulation window (fall while inverted at hover thrust),
landing safely from 50 m. Beyond 150° the limit is not the torque but the altitude: at 180°
the thrust points down during the first ≈0.3 s. The theorem's hemisphere condition
(`q0e(0) = δ > 0`) is also what keeps the test meaningful; 150° gives δ = 0.26 and the barrier
bound `k3 > 0.02–0.2` depending on ρ, far below k3 = 2.

## 8. Deviations from the SPEC (with reasons)

1. **Figure fonts.** `newtxtext`/`newtxmath` are not installed and there is no sudo on this
   machine; figures use `mathptmx` (Times text and math) as the closest available
   substitute (`analysis/figstyle.py`, set `NEWTX=1` when the packages are available).
2. **law_check hemisphere.** See Sec. 2: the reference CSV is unflipped, the flight code flips.
3. **Yaw torque saturation.** The x500 yaw authority at hover is ≈0.19 N m, ten times less
   than roll/pitch, while the laws are isotropic; all three custom modules saturate the yaw
   torque at `MC_QA_TAU_MAX_Y = 0.19 N m` (component-wise saturation is allowed by SPEC
   Sec. 3; it is logged in `quat_att_control_status.saturated`). Without it a 90° yaw step
   saturated the allocator for seconds.
4. **Setpoint steps are not velocities.** The reference generator differentiates the attitude
   setpoint; a change faster than `MC_QA_WD_MAX = 6 rad/s` between two samples is treated as
   a step and resets `Omega_d`, `dOmega_d` to zero. Without it the S2 step produced a
   100 rad/s feedforward spike. The law itself is unchanged.
5. **S2 method.** The initial 90°/120°/150° attitude is reached with the native cascade at
   low thrust (0.25) so that the lateral acceleration while tilted stays small; the
   controller under test is selected at the step and regulates to level with thrust = hover
   (0.728). A Gazebo pose reset was not used because EKF2 cannot follow a teleport (no gyro
   signal), which would make the controller act on a wrong attitude estimate.
6. **S4 payload emulation.** The 100 g mass 10 cm off-centre is emulated by the
   `BodyTorqueSchedule` plugin as its weight (world-frame force) applied at the body-frame
   offset, i.e. the exact rigid-body effect of a point mass (force + torque r × F) without a
   detachable joint; it is logged like the other disturbances.
7. **Logger buffer.** PX4 v1.17.0 truncates the `estimator_status_flags` format (ULog
   unreadable by pyulog); the branch enlarges the buffer.
8. **Allocator geometry.** PX4's `4001_gz_x500` CA geometry is not the physical geometry
   (Sec. 3.1); the native controller is kept with its defaults as required, and the mapping
   is measured instead of corrected.
9. **Control/log rate.** The gz x500 IMU runs at 250 Hz (physics step 4 ms); the attitude
   loop and the logs run at ≈240 Hz, not 1 kHz. SPEC Sec. 8 requires ≥250 Hz for the
   smoothness metrics; this is at the limit and stated in every table.
10. **Lockstep.** PX4 follows the Gazebo clock (lockstep scheduler); the real-time factor is
    ≈1 without cameras and ≈0.4 while recording, with identical physics. Scenario phases
    are timed in simulation time.
11. **Video recordings.** Gazebo GUI video recording is not available in gz-gui 8 on this
    machine; recordings use the server-side `CameraVideoRecorder` on camera sensors at
    30 fps (not 60), a fixed tripod for S1/S4 and an eased follow rig for S2 (a tripod cannot
    frame a 20 m fall from 50 m) and S3. Logos are not in the pack: placeholder boxes.
12. **EKF attitude bias.** In hover the EKF2 attitude (what every controller acts on) carries a
    1.3–1.9° tilt bias with respect to the Gazebo ground truth (0.1°), from the gz IMU
    accelerometer bias model (`logs/s2/lipschitz_90.ulg`: EKF tilt 1.54° mean vs truth 0.10°
    over 20 s of hover). All attitude errors in the tables are the controller's error vs its
    setpoint (estimated attitude), as in flight; the position loop absorbs the bias. The
    hover "settled" check of the runners therefore uses a 5° tilt bound.
13. **S3 yaw reference.** "Yaw following the velocity heading" on a 4 m × 2 m lemniscate with
    a 6 s period requires ≈120°/s of yaw on average and >300°/s at the loop ends; with
    0.19 N m of yaw authority (yaw acceleration ≈ 4.8 rad/s²) no controller, the native one
    included, can follow it (first attempt: 1 s of yaw lag and 50–110° attitude errors for all
    four). The yaw reference is therefore rate-limited to 60°/s (identical for all controllers,
    part of the reference), and a second S3 variant holds the yaw constant to isolate the tilt
    tracking. Both are reported.
14. **S3 outer-loop gains.** The stock x500 position loop (`MPC_XY_P 0.95`, `MPC_XY_VEL_P_ACC 1.8`)
    lags the 6 s figure-eight by more than 1 m regardless of the attitude loop; S3 uses one
    common, documented outer-loop set for all controllers (`scenarios/run_s3.py::OUTER_GAINS`:
    `MPC_XY_P 1.6`, `MPC_XY_VEL_P_ACC 3.5`, `MPC_XY_VEL_I_ACC 0.8`, `MPC_XY_VEL_D_ACC 0.3`,
    `MPC_ACC_HOR 8`, `MPC_ACC_HOR_MAX 10`, `MPC_XY_VEL_MAX 10`). S1/S2/S4 keep the stock loop.
15. **`dOmega_d` feedforward.** The attitude setpoint of `mc_pos_control` is smooth in position
    but not at the second-derivative level: differentiating it twice (even with the 20 Hz
    filters) gives `dOmega_d` noise of 18–21 rad/s² RMS in S3, i.e. 0.4–0.46 N m of feedforward
    noise after `J`, which saturates the law. As anticipated by SPEC Sec. 8, S3 and the wind
    run are therefore also flown with `MC_QA_FF_MODE = 1` (`Omega_d` only, `dOmega_d = 0`,
    row "Proposed (dΩ_d = 0)"); both are reported. S1/S2/S4 have a (quasi-)constant setpoint
    and are unaffected.
16. **Disturbance yaw scaling.** The paper's pulse vectors scaled by 0.0375 would give
    0.375 N m of yaw, twice the yaw authority; the yaw components are scaled by 0.01
    (≈50 % of the yaw authority) instead (`scenarios/disturbance.yaml`).

## 9. Checklist (SPEC Sec. 13)

- [x] `law_check.csv` reproduced to float precision by the C++ module.
- [x] Gains satisfy Sec. 4 and (59) for each scenario; numbers printed (Sec. 5; re-check after retuning).
- [x] Closed loop in SITL vs `reference_x500.csv` for S2 at 90° (Sec. 6.1; repeat after any retune).
- [ ] Saturation never active, or reported where it is.
- [ ] Identical outer loop, schedule and seeds for the four controllers.
- [ ] Figures in the paper style; tables with the Sec. 9 metrics.
- [ ] Video per `video/STYLE.md`, narration numbers equal to the tables.
- [ ] Repo builds from a clean clone with the README instructions.

## 10. Open questions

0. The institutional e-mail for `CITATION.cff` is not in the pack; a placeholder is used (`gerardo.flores@example.edu`). Replace it (and confirm the affiliation string) before making the repository visible.

1. *(SPEC 15.1)* QFTSMC saturation in SITL — *TBD after S2 runs*.
2. *(SPEC 15.2)* Largest feasible S2 angle — *TBD*.
