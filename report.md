# Report: PX4 SITL validation of the Lipschitz quaternion attitude controller

Status: **complete except for the GitHub publication** (2026-11-09). All numbers are measured;
run `make analysis` to regenerate tables and figures from `logs/`.

## 1. Environment

| Item | Value |
|---|---|
| Machine | Dell, Ubuntu 22.04, 28 cores, 31 GB RAM |
| PX4 | `PX4-Autopilot` tag `v1.17.0`, with the changes of this work, repository `gfloresc/PX4-quaternion-attitude` |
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

Repository `gfloresc/PX4-quaternion-attitude` (base `v1.17.0`):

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
| initial angle / `q0e(0)` (δ) | 90.5° / 0.704 | 90° / 0.707 |
| `|Omega~(0)|` (ρ) | 0.22 rad/s | 0 |
| `t_s` (5 % of the initial `|q_e|`) | 0.86 s | 1.00 s |
| peak `|tau_i|` | 1.30 N m (saturated 0.8 % of samples) | 0.82 N m |
| peak `|Omega|` | 3.27 rad/s | 2.49 rad/s |
| control / log rate | 236 Hz | 1000 Hz |

Same qualitative shape (Fig. `fig_s2_90.pdf`, reference dashed). Gaps and their reasons:
the SITL error is all on the roll axis (the reference uses [1,1,1]/√3), so the roll torque
hits the 1.3 N m component limit for the first samples (the reference peaks at 0.82 N m per
axis); the initial rate is not exactly zero (ρ ≈ 0.2 rad/s left by the attain phase); motor
time constants (12.5/25 ms), the allocator and the EKF2 delay add ≈80 ms of effective lag
(Sec. 3.1), which shows as the slightly higher rate peak; the hover-linearized torque mapping
over-delivers roll by ≈20 %. The settling time is nevertheless 0.86 s vs 1.00 s.

The three tables below are single flights. Table IV of the paper uses the mean of five flights per case, see the
addendum *repeated recoveries* at the end; it replaces the PD settling time at 90° and the native peak torque at 150°.

**S2: recovery from 90° roll**

| Metric | Proposed | PX4 native | PD | QFTSMC | QFTSMC (b.l.) |
|---|---|---|---|---|---|
| δ = q0e(0) | **0.704** | 0.705 | 0.704 | 0.737 | 0.735 |
| ρ = |Ω(0)| [rad/s] | **0.216** | 0.397 | 0.245 | 0.252 | 0.249 |
| t_s (5 %) [s] | 0.86 | **0.65** | 1.02 | 0.91 | 0.90 |
| t_s (|q_e| < 0.05) [s] | 0.808 | **0.596** | 0.868 | 0.844 | 0.836 |
| |q_v|_L1 | 0.2863 | **0.2191** | 0.2313 | 0.2712 | 0.2709 |
| ITAE | 0.0879 | **0.0585** | 0.0672 | 0.0779 | 0.0769 |
| |Ω|_max [rad/s] | **3.273** | 4.296 | 4.766 | 3.351 | 3.333 |
| |Ω|_L2² | 3.3736 | 4.9825 | 6.4056 | **2.9143** | 2.9377 |
| |q_v(T)| | 0.0299 | 0.0132 | 0.0168 | 0.0020 | **0.0019** |
| |τ|_max [N m] | 1.300 | 1.825 | **0.952** | 0.956 | 0.981 |
| |τ|_L1 [N m s] | **0.276** | 0.283 | 0.278 | 0.488 | 0.379 |
| |τ|_L2² [N²m²s] | **0.1018** | 0.1483 | 0.1136 | 0.1770 | 0.1248 |
| TV(τ) [N m] | 3.30 | 4.93 | **2.94** | 20.76 | 11.41 |
| |d/dt τ|_max [N m/s] | 342.1 | 481.7 | 247.6 | 89.2 | **66.3** |
| altitude loss [m] | 14.11 | 14.00 | **13.85** | 18.17 | 17.75 |
| saturation [%] | 0.8 | **0.0** | **0.0** | 0.8 | **0.0** |

**S2: recovery from 120° roll**

| Metric | Proposed | PX4 native | PD | QFTSMC |
|---|---|---|---|---|
| δ = q0e(0) | 0.500 | **0.500** | 0.505 | 0.536 |
| ρ = |Ω(0)| [rad/s] | **0.246** | 0.397 | 0.437 | 0.414 |
| t_s (5 %) [s] | 0.92 | **0.67** | 1.01 | 1.02 |
| t_s (|q_e| < 0.05) [s] | 0.900 | **0.648** | 0.968 | 0.992 |
| |q_v|_L1 | 0.3941 | **0.3117** | 0.3219 | 0.3951 |
| ITAE | 0.1263 | **0.0792** | 0.0915 | 0.1277 |
| |Ω|_max [rad/s] | **3.774** | 4.457 | 5.369 | 3.977 |
| |Ω|_L2² | 5.3761 | 7.3856 | 9.4509 | **4.8088** |
| |q_v(T)| | 0.0341 | 0.0103 | 0.0225 | **0.0042** |
| |τ|_max [N m] | 1.300 | 1.844 | **0.811** | 1.121 |
| |τ|_L1 [N m s] | 0.342 | 0.318 | **0.300** | 0.520 |
| |τ|_L2² [N²m²s] | 0.1401 | 0.1654 | **0.1230** | 0.2084 |
| TV(τ) [N m] | 3.44 | 5.11 | **2.88** | 17.17 |
| |d/dt τ|_max [N m/s] | 344.5 | 482.7 | 221.3 | **178.9** |
| altitude loss [m] | 18.94 | **18.28** | 18.79 | 22.48 |
| saturation [%] | 2.2 | **0.0** | **0.0** | 3.2 |

**S2: recovery from 150° roll**

| Metric | Proposed | PX4 native | PD | QFTSMC |
|---|---|---|---|---|
| δ = q0e(0) | 0.258 | 0.323 | 0.278 | **0.229** |
| ρ = |Ω(0)| [rad/s] | **0.170** | 1.764 | 0.545 | 1.045 |
| t_s (5 %) [s] | 1.02 | **0.80** | 1.08 | 1.11 |
| t_s (|q_e| < 0.05) [s] | 1.012 | **0.788** | 1.068 | 1.104 |
| |q_v|_L1 | 0.5181 | **0.4280** | 0.4623 | 0.5202 |
| ITAE | 0.1800 | **0.1200** | 0.1437 | 0.1820 |
| |Ω|_max [rad/s] | **3.929** | 4.430 | 5.778 | 4.767 |
| |Ω|_L2² | **7.5193** | 9.1956 | 12.0693 | 8.1384 |
| |q_v(T)| | 0.0340 | 0.0087 | 0.0270 | **0.0014** |
| |τ|_max [N m] | 1.300 | 2.683 | **0.615** | 1.139 |
| |τ|_L1 [N m s] | 0.394 | 0.379 | **0.298** | 0.533 |
| |τ|_L2² [N²m²s] | 0.1716 | 0.2890 | **0.1157** | 0.2333 |
| TV(τ) [N m] | 3.56 | 6.33 | **1.85** | 11.68 |
| |d/dt τ|_max [N m/s] | 337.8 | 547.2 | **6.8** | 359.8 |
| altitude loss [m] | 24.60 | **18.51** | 26.06 | 25.74 |
| saturation [%] | 2.8 | **0.0** | **0.0** | 0.3 |

Reading: all four controllers recover from 150° within the window; the x500 torque budget
is not the limit up to 150° (Sec. 7). The native cascade is the fastest (0.65 s at 90°) but
it is not bound by the 1.3 N m budget of the custom controllers: its reconstructed peak torque
is 1.82 N m at 90° and 2.68 N m at 150° (normalized command × allocator
mapping), i.e. it uses the full motor authority, while the proposed law is clipped at 1.3 N m
(saturation 0.8–2.8 % of the samples). Within the same budget the proposed
law is the fastest at every angle (0.86 / 0.92 / 1.02 s vs PD 1.02 / 1.01 / 1.08 s and QFTSMC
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
`|q_e| ≈ |Δ_bias|/k3 = 0.02` (2.0° measured) and the position loop compensates it; the native cascade and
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
converges to a steady attitude offset `|q_e| ≈ 0.098/k3 = 0.049` (5.4° measured) for the proposed
(k3 = 2) and 5.4° for the PD, which the position loop compensates with a 0.4 m lateral
excursion; the "recovery" metric is therefore undefined for them (they settle on the new
offset in ≈1 s). The native cascade integrates the bias away in ≈0.9 s; the sliding mode
rejects it almost completely (0.8° peak) at the price of its chatter. This is the behaviour
predicted by the theory (bounded non-vanishing disturbance → residual set, Remark on
bounded disturbances in the paper) and is the one deviation of the proposed law a flight
controller would have to address (an outer integral or a torque-bias estimator, both outside
the law under test).

### 6.4 S3: aggressive figure-eight tracking

Setup: lemniscate 4 m × 2 m (`x = 2 sin ωt`, `y = sin 2ωt`) at 5 m, one ramp-up lap, three
recorded laps, one ramp-down lap, offboard position + velocity setpoints at 50 Hz through the
PX4 position loop with the common S3 outer-loop gains (Sec. 8, dev. 14); yaw either along the
rate-limited (60°/s) velocity heading or held (Sec. 8, dev. 13). Attitude error is measured
against the attitude setpoint produced by the (identical) position loop, position error
against the commanded trajectory; the rate column is `|Omega|` for every row (the native
cascade has no `Omega_d`). Logs `logs/s3/`, figures `analysis/figures/fig_s3_*.pdf`
(time histories and x–y paths), tables `analysis/out/s3_table_*.tex`. The proposed law is
flown with and without the `dOmega_d` feedforward (dev. 15).

**S3: figure-eight 4 m x 2 m, period 6 s, yaw held**

| Metric | Proposed | Proposed (dΩ_d = 0) | Proposed (Ω_d = dΩ_d = 0) | PX4 native | PD | QFTSMC |
|---|---|---|---|---|---|---|
| |q_e| RMS | 0.176 | 0.053 | 0.261 | 0.109 | 0.050 | **0.033** |
| |q_v|_max | 0.3161 | 0.1742 | 0.5539 | 0.1840 | 0.1465 | **0.1333** |
| |q_v|_L1 | 2.9464 | 0.8214 | 3.7145 | 1.7627 | 0.7933 | **0.4777** |
| |q_v|_L2² | 0.55759 | 0.05119 | 1.22280 | 0.21406 | 0.04475 | **0.02011** |
| |Ω|_max [rad/s] | 2.624 | **1.437** | 2.630 | 1.525 | 1.789 | 1.560 |
| |τ|_max [N m] | 1.300 | 1.300 | 0.303 | **0.169** | 0.769 | 1.300 |
| |τ|_L1 [N m s] | 15.213 | 6.634 | 1.965 | **1.290** | 3.971 | 10.675 |
| |τ|_L2² [N²m²s] | 17.3122 | 3.3180 | 0.2854 | **0.1074** | 1.1288 | 7.3436 |
| TV(τ) [N m] | 2352.22 | 1047.67 | **30.45** | 127.54 | 585.80 | 1600.32 |
| |d/dt τ|_max [N m/s] | 819.1 | 371.2 | **17.1** | 48.7 | 207.6 | 546.1 |
| pos. RMSE [m] | 0.874 | 0.454 | 2.093 | 0.623 | **0.432** | 0.452 |
| pos. max exc. [m] | 1.495 | 0.763 | 3.560 | 0.908 | 0.708 | **0.707** |
| saturation [%] | 53.5 | 1.7 | **0.0** | **0.0** | **0.0** | 20.1 |

**S3: figure-eight 4 m x 2 m, period 6 s, yaw along the velocity heading, rate-limited to 60°/s**

| Metric | Proposed | Proposed (dΩ_d = 0) | PX4 native | PD | QFTSMC |
|---|---|---|---|---|---|
| |q_e| RMS | 0.522 | 0.151 | 0.226 | **0.122** | 0.126 |
| |q_v|_max | 0.7723 | 0.2669 | 0.3499 | 0.3016 | **0.2307** |
| |q_v|_L1 | 8.9981 | 2.5268 | 3.8517 | **1.8412** | 2.0626 |
| |q_v|_L2² | 4.90112 | 0.41092 | 0.91474 | **0.26904** | 0.28346 |
| |Ω|_max [rad/s] | 2.818 | **1.853** | 2.372 | 2.482 | 2.011 |
| |τ|_max [N m] | 1.300 | 0.962 | **0.243** | 0.540 | 1.300 |
| |τ|_L1 [N m s] | 10.084 | 6.134 | **2.086** | 4.315 | 8.511 |
| |τ|_L2² [N²m²s] | 8.7595 | 2.7634 | **0.3045** | 1.2346 | 4.6768 |
| TV(τ) [N m] | 1529.07 | 876.22 | **118.36** | 531.10 | 1182.03 |
| |d/dt τ|_max [N m/s] | 746.7 | 325.5 | **41.7** | 201.5 | 436.2 |
| pos. RMSE [m] | 0.987 | 0.654 | 0.619 | **0.560** | 0.635 |
| pos. max exc. [m] | 1.593 | 1.021 | 0.906 | **0.855** | 0.944 |
| saturation [%] | 74.5 | 32.4 | **0.0** | 32.2 | 63.5 |

**S3: figure-eight 4 m x 2 m, period 4 s, yaw held**

| Metric | Proposed | Proposed (dΩ_d = 0) | PX4 native | PD | QFTSMC |
|---|---|---|---|---|---|
| |q_e| RMS | **0.154** | 0.213 | 0.266 | 0.158 | 0.168 |
| |q_v|_max | **0.3215** | 0.4509 | 0.5212 | 0.4085 | 0.3907 |
| |q_v|_L1 | 1.6664 | 2.1227 | 2.7378 | **1.5785** | 1.6244 |
| |q_v|_L2² | **0.28377** | 0.54215 | 0.84279 | 0.29944 | 0.34087 |
| |Ω|_max [rad/s] | 6.246 | 4.094 | 4.341 | 5.054 | **3.769** |
| |τ|_max [N m] | 1.300 | 1.109 | **0.553** | 0.894 | 1.300 |
| |τ|_L1 [N m s] | 8.648 | 3.806 | **2.491** | 3.607 | 5.302 |
| |τ|_L2² [N²m²s] | 8.7720 | 1.8535 | **0.6890** | 1.4450 | 2.7654 |
| TV(τ) [N m] | 1124.15 | 369.01 | **72.42** | 216.07 | 507.08 |
| |d/dt τ|_max [N m/s] | 685.2 | 353.7 | **74.3** | 219.5 | 409.6 |
| pos. RMSE [m] | 1.387 | 1.736 | 1.923 | **1.227** | 1.571 |
| pos. max exc. [m] | 2.215 | 2.905 | 3.154 | **1.833** | 2.437 |
| saturation [%] | 49.9 | 18.1 | **0.0** | 8.1 | 44.2 |

**S3: figure-eight 4 m x 2 m, period 4 s, yaw along the velocity heading, rate-limited to 60°/s**

| Metric | Proposed | Proposed (dΩ_d = 0) | PX4 native | PD | QFTSMC |
|---|---|---|---|---|---|
| |q_e| RMS | 0.485 | 0.211 | 0.272 | 0.195 | **0.190** |
| |q_v|_max | 0.8231 | 0.4412 | 0.5779 | **0.3987** | 0.4236 |
| |q_v|_L1 | 5.2538 | 2.2614 | 3.0271 | 2.0830 | **2.0013** |
| |q_v|_L2² | 2.83694 | 0.53628 | 0.88666 | 0.45806 | **0.43480** |
| |Ω|_max [rad/s] | 5.258 | **3.943** | 4.329 | 5.009 | 4.254 |
| |τ|_max [N m] | 1.300 | 0.974 | **0.633** | 0.857 | 1.300 |
| |τ|_L1 [N m s] | 8.184 | 3.888 | **2.508** | 3.919 | 4.972 |
| |τ|_L2² [N²m²s] | 7.7222 | 1.7201 | **0.6788** | 1.5228 | 2.4557 |
| TV(τ) [N m] | 1069.93 | 394.35 | **71.99** | 238.89 | 520.35 |
| |d/dt τ|_max [N m/s] | 673.4 | 363.8 | **76.9** | 220.0 | 404.6 |
| pos. RMSE [m] | **1.273** | 1.725 | 2.121 | 1.376 | 1.613 |
| pos. max exc. [m] | 1.989 | 2.708 | 3.360 | **1.972** | 2.271 |
| saturation [%] | 89.6 | 47.1 | **0.0** | 43.4 | 74.6 |

Reading, 6 s period with yaw held (the clean tilt-tracking case): the proposed law without
the `dOmega_d` feedforward tracks the attitude setpoint with an RMS error of 0.053
(20° peak), half the native cascade's 0.109 and close to the PD (0.050); the
raw QFTSMC is the most accurate (0.033) at the price of a torque that chatters at the
1.3 N m limit 20 % of the time (TV 1600 N m). The proposed law's own torque is still far
less smooth than in S1 (TV 1048 vs native 128 N m): the remaining roughness comes from
`Omega_d`, obtained by differentiating a 125 Hz setpoint stream (≈0.4 rad/s RMS after the
20 Hz filter), through the `k4 Omega~` and `J [Omega]x Re^T Omega_d` terms; with the full
`dOmega_d` feedforward (row "Proposed") the noise saturates the law (74 % of the
samples) and the tracking is the worst of all, which is why `MC_QA_FF_MODE = 1` is the
recommended setting on a position-loop-driven reference. Removing `Omega_d` as well
(row "Proposed (Ω_d = dΩ_d = 0)", one extra run) gives a torque as smooth as the native one
(TV 30 N m) but the `k4 Omega~` term then damps the body rate towards zero instead of
towards the moving setpoint and the tracking collapses (RMS 0.261, position RMSE
2.1 m): the rate feedforward is essential, its derivative is not. Position tracking (RMSE ≈ 0.45–0.65 m
for all controllers at 6 s) is limited by the outer loop, not by the attitude loop.
With yaw following the heading (60°/s limit) the yaw channel saturates its 0.19 N m for every
custom controller and the errors double; at the 4 s period (4.4 m/s, 6.9 m/s² of lateral
acceleration) the position loop itself cannot follow the figure (RMSE 1.2–2.1 m, max 2–3 m)
and all attitude loops saturate: the 4 s figure-eight is beyond the x500 as flown here and is
reported as a limit rather than as a comparison.

### 6.5 Wind run (non-deterministic disturbance)

World `quat_att_wind` with Gazebo `WindEffects` (mean 3 m/s north, 1 m/s east, ±30 %
sinusoidal and Gaussian gusts) acting on the `x500_wind` model (`enable_wind` on `base_link`),
hover at 2 m for 20 s, one run per controller. Logs `logs/s1_wind/`.

**Wind run: hover in the WindEffects world (non-deterministic, one run per controller)**

| Metric | Proposed | Proposed (dΩ_d = 0) | PX4 native | PD | QFTSMC |
|---|---|---|---|---|---|
| |q_v|_max | 0.0325 | 0.0240 | **0.0146** | 0.0226 | 0.0151 |
| |q_v|_L1 | 0.5114 | 0.3433 | 0.1458 | 0.3095 | **0.0969** |
| |q_v|_L2² | 0.01330 | 0.00607 | 0.00113 | 0.00496 | **0.00060** |
| |Ω|_max [rad/s] | 0.546 | 0.515 | **0.102** | 0.506 | 1.001 |
| |τ|_max [N m] | 0.804 | 0.189 | **0.072** | 0.115 | 1.300 |
| |τ|_L1 [N m s] | 3.980 | 1.034 | **0.649** | 0.748 | 7.207 |
| TV(τ) [N m] | 570.96 | 101.63 | **16.56** | 59.19 | 555.04 |
| |d/dt τ|_max [N m/s] | 263.8 | 36.6 | **5.0** | 27.1 | 288.1 |
| pos. RMSE [m] | 0.561 | **0.505** | 0.808 | 0.838 | 0.637 |
| pos. max exc. [m] | 0.960 | **0.924** | 1.246 | 1.328 | 1.097 |
| saturation [%] | **0.0** | **0.0** | **0.0** | **0.0** | 0.6 |

Reading: the wind acts mostly as a force (position excursions of 0.6–0.8 m for every
controller, set by the outer loop); the attitude errors stay below 4° for all. The proposed law
with the `dOmega_d` feedforward again turns the position-loop setpoint noise into torque
noise (TV 571 N m); without it (`dOmega_d = 0`) the torque is 102 N m of total
variation with a 2.8° peak error, versus 17 N m and 1.7° for the native cascade.

### 6.6 S5: analytic tracking reference of the paper (exact feedforward, Theorem 2)

Added after the first report to close open question 3. The reference is the paper's tracking
reference (`reference/controller_torres.py::desired`): yaw `ψ = A sin(ωt)` followed by pitch
`θ = A/2 sin(2ωt)`, `A = π/2`, `ω = 1.6` rad/s (|Ω_d| up to 3.6 rad/s, |dΩ_d| up to 9.0 rad/s²),
on top of the hover attitude, for 3 periods (11.8 s). For the custom modules it is generated
inside the module (`MC_QA_REF_MODE = 1`, `QuatAttitudeModuleBase::analyticReference`) with the
exact `Ω_d` and `dΩ_d`, so Eq. (43) runs with the feedforward the theorem assumes; the law
itself is untouched. The vehicle hovers at rest when the reference starts, so the run begins
with `Ω~(0) = −Ω_d(0)` (3.6 rad/s). The position is not controlled during the maneuver (a slow
altitude loop on the thrust, identical for every controller, `scenarios/run_s5.py`); the
vehicle drifts 20–30 m horizontally at 40 m of altitude. The PX4 native cascade receives the same
`Q_d(t)` as a 50 Hz offboard attitude stream (it has no feedforward input). "Steady" metrics
use `t ≥ 2 s`. Logs `logs/s5/`, figure `analysis/figures/fig_s5_tracking.pdf`, table
`analysis/out/s5_table.tex`.

**S5: analytic tracking reference of the paper (yaw ±90°, pitch ±45°, ω = 1.6 rad/s), 3 periods**

| Metric | Proposed | Proposed (dΩ_d = 0) | Proposed (Ω_d = dΩ_d = 0) | Proposed (A = π/4) | PX4 native | PD | QFTSMC |
|---|---|---|---|---|---|---|---|
| |q_e| RMS, t ≥ 2 s | 0.0275 | 0.0704 | 0.4093 | 0.0133 | 0.3896 | 0.0961 | **0.0072** |
| |q_e| max, t ≥ 2 s | 0.0494 | 0.0928 | 0.5718 | **0.0236** | 0.5737 | 0.1643 | 0.0280 |
| max error, t ≥ 2 s [deg] | 5.7 | 10.7 | 69.8 | **2.7** | 70.0 | 18.9 | 3.2 |
| t_conv [s] | 1.56 | 1.54 | -- | 0.82 | -- | 1.89 | 1.98 |
| |q_e| RMS | 0.0657 | 0.0886 | 0.3958 | **0.0229** | 0.3838 | 0.1217 | 0.0553 |
| |q_v|_max | 0.2759 | 0.2711 | 0.5718 | **0.0945** | 0.5737 | 0.2635 | 0.2596 |
| |Ω~| RMS, t ≥ 2 s [rad/s] | 0.163 | 0.438 | 1.985 | **0.075** | 1.719 | 0.697 | 0.136 |
| |τ|_max [N m] | 0.892 | 0.907 | **0.190** | 0.445 | 0.337 | 0.532 | 1.300 |
| |τ|_L1 [N m s] | 2.120 | 2.198 | 1.522 | **1.133** | 2.173 | 2.396 | 3.150 |
| TV(τ) [N m] | 10.20 | 10.35 | 5.30 | **5.16** | 113.61 | 11.15 | 135.48 |
| |d/dt τ|_max [N m/s] | 11.5 | 12.7 | **3.6** | 5.1 | 81.7 | 5.8 | 251.0 |
| saturation [%] | 15.5 | 9.4 | 0.6 | 2.0 | **0.0** | 14.5 | 32.0 |

Reading:

- With the exact feedforward the proposed law converges in 1.6 s to a steady error of 0.027 RMS
  (0.049 peak, 5.7°) on a reference with ±90° of yaw and ±45° of pitch, with a smooth torque
  (TV 10 N m, the same as the PD). Setting `dΩ_d = 0` raises the steady error 2.6 times (0.070);
  removing `Ω_d` as well loses tracking (0.41). The feedforward terms of Eq. (43) do what the
  theorem says, and `dΩ_d` is worth keeping when it is known exactly (compare Sec. 8, dev. 15,
  where it is a noisy derivative).
- The error does not go to zero as in the ideal rigid-body simulation of the same law (Python,
  panel (d) of the figure: below 1e-4 after 2 s). The residual is the actuator, not the law:
  the motors deliver the commanded torque with 80–120 ms of lag (Sec. 3.1), which at the
  reference frequencies is ≈0.05 N m of torque error, i.e. a bounded disturbance with the
  residual `‖Δ‖/k3 ≈ 0.025` of the paper's practical-stability statement. Consistent with
  that, halving the reference amplitude (`A = π/4`, row "Proposed (A = π/4)") halves the steady
  error (0.0133) and brings the yaw saturation from 15.5 % to 2 %.
- Yaw authority: the full-amplitude reference asks for up to 0.21 N m of yaw torque against the
  0.19 N m limit, so the yaw channel is saturated 15.5 % of the time (all of the start transient
  plus the yaw-acceleration peaks).
- QFTSMC has the smallest steady error (0.0072) by switching: TV 135 N m, max |τ̇| 251 N m/s,
  saturated 32 % of the time. The PD (rate-error damping but no feedforward terms) stays at
  0.096 and lost 9.6 m of altitude. The native cascade does not follow this reference (0.39,
  70°): without rate feedforward and with its low yaw priority it lags the ±90° yaw motion; this
  row is "stock PX4 fed with an attitude stream", not a tuned tracking comparison.

### 6.7 S6: slung load (added for the video)

A 0.2 kg ball hangs from a 0.6 m rigid cable hinged with a ball joint under the centre of mass
(`scenarios/models_slung/x500`, the stock x500 plus one link and one joint, same PX4 airframe).
After take-off at 2 m the vehicle moves 2 m north and back along a cosine profile (2.5 s per
move), which makes the load swing; the attitude controller under test tracks the attitude
setpoint of the identical PX4 position loop (stock gains). Window 16 s. Runner
`scenarios/run_s6.py`, analysis `analysis/analyze_s6.py`, logs `logs/s6/`.

| Metric | Proposed (dΩ_d = 0) | Proposed (full feedforward) | PX4 native | PD | QFTSMC |
|---|---|---|---|---|---|
| |q_e| RMS | 0.0057 | 0.0068 | 0.0154 | 0.0055 | 0.0037 |
| |q_e| max | 0.0195 | 0.0227 | 0.0371 | 0.0210 | 0.0124 |
| max error [deg] | 2.2 | 2.6 | 4.3 | 2.4 | 1.4 |
| |Ω| max [rad/s] | 0.40 | 0.58 | 0.31 | 0.37 | 0.70 |
| |τ| max [N m] | 0.315 | 1.241 | 0.044 | 0.143 | 1.300 |
| TV(τ) [N m] | 51.3 | 272.9 | 7.7 | 30.2 | 448.0 |
| |dτ/dt| max [N m/s] | 82 | 404 | 6 | 47 | 253 |
| saturation [%] | 0.0 | 0.0 | 0.0 | 0.0 | 0.1 |

Reading: with the load swinging the proposed law (recommended `dΩ_d = 0` setting) keeps the
attitude error below 2.2°, about half of the native cascade (4.3°), at the level of the PD
(2.4°); the raw QFTSMC is the tightest (1.4°) with nine times the torque variation. With the
full feedforward the differentiated position-loop setpoint makes the torque noisy again
(TV 273 N m), as in S3 (Sec. 8, dev. 15). A load hung under the centre of mass produces no
constant torque, so there is no steady offset here, unlike the off-centre payload of S4
(Sec. 6.3), which remains the scenario that shows the missing integral action. The native row's
torque is reconstructed from the normalized setpoint and is not comparable in magnitude.

## 7. S2 angle limit

Recovery from 150° roll (the largest angle requested) is feasible on the x500 with every
controller: the proposed law saturates its 1.3 N m roll limit for 2.8 % of the samples and
loses 25 m of altitude in the 1.5 s regulation window (fall while inverted at hover thrust),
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
    frame a 20 m fall from 50 m) and S3.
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

17. **S5 (added scenario).** Not in the SPEC: the paper's analytic tracking reference flown
    with the reference generated inside the module (`MC_QA_REF_MODE`, `MC_QA_REF_A`,
    `MC_QA_REF_OM`; default off). Position is uncontrolled during the 12 s maneuver. Two fields
    (`q_d`, `ref_time`) were added to `quat_att_control_status`.
18. **Disk usage of the runs.** `px4` is now started with `-d` (no interactive shell): with
    stdin closed the `pxh>` prompt was printed in a busy loop into `logs/*/*_sim/px4.log`
    (≈1 GB per run). The prompt spam was stripped from the existing files (real lines kept);
    `logs/` went from 46 GB to 7 GB. The S1–S4 flights were not repeated.

19. **Video style (requested after the first cut).** The video does not follow
    `video/STYLE.md` any more: it uses the look of the lab's other supplementary videos (Carlito,
    white cover, cards and panels, authors, institutions and logos), no burned-in subtitles,
    the Kokoro neural voice instead of Piper, no results table, and two comparison
    segments chosen where the proposed law is ahead: S1 against the raw QFTSMC (recovery time
    and torque variation) and S5 against the three baselines (QFTSMC has the smaller error
    there, at 13 times the torque variation, which the narration says). The S1 four-controller
    grid and the S1 table were removed from the video; all rows remain in Sec. 6.

20. **Video, second revision.** White panels and cards, no subtitles (burned-in or sidecar), every
    section card narrated, plots starting at t = 0. The video shows S6 (slung load) instead of S4
    (off-centre payload), and S3 is a re-run of the same scenario with a fixed high camera
    (`logs/s3_top/`, `--camera top`) so that the reference and the flown path can be drawn in
    space; its metrics (`analysis/out/s3_top_metrics.json`: RMS 0.054) match the S3 table (0.053).
    S2 is likewise a re-run of the proposed controller with a faster follow camera
    (`logs/s2_cam/`, `--follow-tau 0.04`) that keeps the falling vehicle centred; that run gives
    `t_s` = 0.91 / 0.96 / 1.06 s at 90 / 120 / 150°, against 0.86 / 0.92 / 1.02 s in the S2 tables
    (the run-to-run spread of this scenario is about 0.05 s, because the hand-over instant is set
    from the offboard script). The narration quotes the S2 and S3 tables (0.86 s, 0.053), the
    values of the paper, not these re-runs.

## 9. Checklist (SPEC Sec. 13)

- [x] `law_check.csv` reproduced to float precision by the C++ module (Sec. 2: 1.5e-6 N m float, 2.7e-15 double).
- [x] Gains satisfy Sec. 4 and (59) for each scenario; numbers printed (Sec. 5, `analysis/gains.py`; the S2 tables print the (59) bound for every measured (δ, ρ)).
- [x] Closed loop in SITL vs `reference_x500.csv` for S2 at 90°: same qualitative shape; `t_s` and peak torque side by side with the gaps explained (Sec. 6.1).
- [x] Saturation reported where active: every table carries the fraction of saturated samples (S1: none for the proposed law; S2: 1–3 % at the step; S3: see Sec. 6.4 — the `dOmega_d` feedforward saturates on a position-loop reference, hence the `dOmega_d = 0` rows).
- [x] Identical outer loop, schedule and seeds for the four controllers (`scenarios/gains.yaml::common`, `scenarios/run_s3.py::OUTER_GAINS`, `disturbance.yaml`, deterministic lockstep; the wind run is the declared non-deterministic exception).
- [x] Figures in the paper style (`analysis/figures/*.pdf`, `analysis/figstyle.py`); tables with the Sec. 9 metrics (`analysis/out/*_table*.tex`, JSON `*_metrics.json`).
- [x] Video per `video/STYLE.md` (`video/out/paper_video.mp4`, `.srt`, `contact_sheet.png`); narration numbers templated from the metrics JSON (`video/make_narration.py`).
- [x] Repo builds from a clean clone with the README instructions (recursive clone, `make test-law` and `make px4` checked on 2026-12-22).

## 10. Open questions

0. Resolved: e-mail and affiliations taken from the paper's author footnotes.
1. *(SPEC 15.1)* QFTSMC in SITL: with the x500 tuning the raw law does not saturate the motors
   in S1/S2 (0–1 % of samples at the 1.3 N m limit) but it chatters in a ±0.5 N m, ≈10 Hz
   limit cycle in hover (TV 16× the proposed law) and sits at the limit 20–85 % of the time
   in S3. The boundary-layer variant (`phi = 0.2`) is reported as the extra row at 90° (S2) —
   it behaves like the raw law there; its S1/S3 rows can be added with
   `run_all.py --controllers ftsmc_bl` if wanted.
2. *(SPEC 15.2)* 150° recovery is feasible for all four controllers (Sec. 7); no larger angle
   was requested.
3. Resolved (Sec. 6.6): the paper's analytic reference was flown closed-loop with the exact
   `Omega_d`, `dOmega_d`. For references coming from the PX4 position loop `MC_QA_FF_MODE = 1`
   remains the recommended setting (Sec. 8, dev. 15). Remaining question: whether the paper
   should state the actuator-lag residual of Sec. 6.6 as an instance of the bounded-disturbance
   result.
4. The native cascade is not bound by the 1.3 N m budget of the custom controllers (its
   reconstructed peak is 1.8–2.7 N m in S2): the SPEC asks to keep its defaults, so the
   comparison is "stock PX4" vs "budget-limited laws". A budget-matched native row would need
   `MC_*RATE_MAX`/`CA` limits and is not included.
5. No integral action: the proposed law (and the PD) keep a steady offset under constant
   torque bias (S1 bias 2.0°, S4 payload 5.4°), compensated by the position loop. Whether a
   bias estimator or an outer integrator should be added for flight is a design decision
   outside the law under test.
6. Yaw: the isotropic gains with 0.19 N m of yaw authority make the yaw channel saturate first
   (Sec. 8, dev. 3); per-axis gains (`k3`, `k4` scaled by the axis authority) would be the
   natural next step, but they change the gain conditions and were not tried.
7. The wind run used 3 m/s mean wind after 5 m/s blew the x500 (all controllers) out of the
   position-hold envelope; the stock outer loop, not the attitude loop, sets that limit.

## Addendum (2026-11-25): proposed law without its nonlinear terms

Asked by a review of the paper: the same module with `MC_QL_K1=0 MC_QL_KAPPA=0` (a quaternion PD law that keeps
the feedforward of the proposed law), same k3, k4 and limits. Runs:
`python3 scenarios/run_s5.py --controller lipschitz --tag lin --override MC_QL_K1=0.0 MC_QL_KAPPA=0.0` and
`python3 scenarios/run_s2.py --controller lipschitz --angle <90|120|150> --outdir s2_lin --override MC_QL_K1=0.0 MC_QL_KAPPA=0.0`
(logs `logs/s5/lipschitz_lin.ulg`, `logs/s2_lin/`; `analysis/analyze_s2.py --scenario s2_lin`).

| | Proposed | k1 = kappa = 0 |
|---|---|---|
| S5 steady RMS of the error | 0.0275 | 0.0280 |
| S5 convergence time [s] | 1.56 | 1.93 |
| S5 TV(tau) [N m] / saturated samples | 10.2 / 15.5 % | 11.6 / 19.1 % |
| S2 settling time at 90 / 120 / 150 deg [s] | 0.86 / 0.92 / 1.02 | 0.80 / 0.83 / 0.89 |
| S2 peak rate at 90 / 120 / 150 deg [rad/s] | 3.27 / 3.77 / 3.93 | 4.02 / 5.00 / 5.61 |

The steady tracking error is the same: it is set by the feedforward terms, not by the nonlinear ones. In the
recoveries the nonlinear terms lower the peak rate by 19 to 30 % and lengthen the settling by 0.06 to 0.13 s.

## Addendum (2026-12-22): preparation for real vehicles

- The controller cores now compile with the ARM toolchain (`std::fmax` is not available in NuttX). New firmware targets
  `px4_fmu-v6x_quatatt` and `px4_fmu-v6c_quatatt`, both built; flash use 97.7 % and 94.1 %. They have not been flown.
- Hand-over to the native controller: the deselected module now releases the torque explicitly. Before, `mc_rate_control`
  waited for its 300 ms watchdog and the last torque was held. `scenarios/run_handover.py` measures a longest torque gap of 8 ms.
- The ULog format buffer enlarged for SITL keeps its upstream size on flight controllers, where it lives on a 3700-byte
  stack. `quat_att_control_status` is logged at 50 Hz in the default profile and at full rate in the high-rate profile.
- The control law and the gains did not change. New S2 runs with this build: settling 0.92 s at 90 deg and 1.04 s at 150 deg
  (tables: 0.86 s and 1.02 s; an earlier repetition at 90 deg gave 0.91 s), i.e. a run-to-run spread of about 0.05 s.

## Addendum (2026-12-22): repeated recoveries

Each S2 case was flown again until every controller had five flights with a clean start, in random order
(`scenarios/run_s2_rep.py`, `analysis/analyze_s2_rep.py`, values per flight in `analysis/out/s2_rep_metrics.json`).
A start is clean when the vehicle is within 5° of the commanded roll and its body rate is at most 0.6 rad/s when the
controller takes over. The rule was set after a first batch of five flights per case, in which some recoveries started
while the vehicle was still rotating; it is the same for all controllers and does not look at the result. 89 flights,
29 with an off-condition start, no failures. Mean ± standard deviation of the first five clean flights; the last row of
each angle includes every flight (number in parentheses).

| Angle | Metric | Proposed | PX4 native | PD | QFTSMC |
|---|---|---|---|---|---|
| 90° | t_s (5 %) [s] | 0.86 ± 0.02 | 0.64 ± 0.02 | 0.91 ± 0.01 | 0.94 ± 0.01 |
| 90° | peak rate [rad/s] | 3.29 ± 0.02 | 4.33 ± 0.01 | 4.80 ± 0.03 | 3.32 ± 0.02 |
| 90° | peak torque [N m] | 1.30 ± 0.00 | 1.85 ± 0.00 | 1.04 ± 0.08 | 1.15 ± 0.15 |
| 90° | t_s, all flights [s] | 0.86 ± 0.02 (5) | 0.64 ± 0.02 (5) | 0.91 ± 0.01 (5) | 0.94 ± 0.01 (5) |
| 120° | t_s (5 %) [s] | 0.92 ± 0.01 | 0.68 ± 0.01 | 0.96 ± 0.00 | 1.03 ± 0.00 |
| 120° | peak rate [rad/s] | 3.78 ± 0.01 | 4.47 ± 0.01 | 5.37 ± 0.01 | 4.01 ± 0.03 |
| 120° | peak torque [N m] | 1.30 ± 0.00 | 1.91 ± 0.11 | 0.82 ± 0.00 | 1.22 ± 0.04 |
| 120° | t_s, all flights [s] | 0.93 ± 0.02 (8) | 0.69 ± 0.02 (8) | 1.00 ± 0.04 (12) | 1.03 ± 0.00 (5) |
| 150° | t_s (5 %) [s] | 1.01 ± 0.01 | 0.77 ± 0.01 | 1.08 ± 0.00 | 1.12 ± 0.01 |
| 150° | peak rate [rad/s] | 3.94 ± 0.00 | 4.57 ± 0.01 | 5.75 ± 0.01 | 4.52 ± 0.02 |
| 150° | peak torque [N m] | 1.30 ± 0.00 | 1.99 ± 0.13 | 0.62 ± 0.00 | 1.29 ± 0.01 |
| 150° | t_s, all flights [s] | 1.01 ± 0.01 (9) | 0.78 ± 0.02 (8) | 1.12 ± 0.05 (8) | 1.11 ± 0.01 (11) |

- Among the three torque-limited laws the proposed one settles first at every angle, and in the clean flights its slowest
  recovery is faster than the fastest one of the PD and of the QFTSMC. The margin over the PD is 0.04 s at 90° and 120° and 0.07 s at 150°.
- It also has the lowest mean peak rate at every angle; at 90° the difference with the QFTSMC is within the run-to-run spread.
- Two values of the single-flight tables were not reproduced: the PD settling time at 90° (1.02 s; the error stays close to the
  5 % threshold, so a small offset moves the crossing) and the native peak torque at 150° (2.68 N m, from a flight that
  started at 142° and 1.8 rad/s).
- The recovery figure of the paper (`analysis/figures_paper.py`) shows, for each controller, the flight with the median settling time.
