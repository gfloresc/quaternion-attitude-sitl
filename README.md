<div align="center">

# Lipschitz Quaternion Attitude Control on PX4

**Fast attitude control without chattering: the control law, the PX4 modules, and the PX4 flights of the paper.**

[![Video](https://img.shields.io/badge/Video-YouTube-e62117?logo=youtube&logoColor=white)](https://youtu.be/No3JCPQHRS4)
[![PX4](https://img.shields.io/badge/PX4-v1.17.0-0b5fa5)](https://github.com/gfloresc/PX4-quaternion-attitude)
[![Gazebo](https://img.shields.io/badge/Gazebo-Harmonic-f58113)](https://gazebosim.org/docs/harmonic)
[![License](https://img.shields.io/badge/License-MIT-2e7d32)](LICENSE)

<a href="https://youtu.be/No3JCPQHRS4"><img src="docs/media/video_thumbnail.jpg" width="820" alt="Watch the video"></a>

**[Watch the video (3:23)](https://youtu.be/No3JCPQHRS4)** &nbsp;·&nbsp; [Quick start](#quick-start) &nbsp;·&nbsp; [Real vehicle](docs/HARDWARE.md) &nbsp;·&nbsp; [Results](#results) &nbsp;·&nbsp; [Cite](#citation)

</div>

---

Code of the paper

> G. Flores and J. Torres, *Fast Without Chattering: Lipschitz Quaternion Feedback for Exponential
> Attitude Regulation and Tracking Under Disturbances* (under review).

The controller replaces the attitude **and** rate loops of PX4 with a single static feedback. It has no
sliding surface, no switching, no observer and no integrator, and the paper proves semi-global exponential
stability with explicit gain conditions.

<div align="center">
<img src="docs/media/recovery_150.gif" width="720" alt="Recovery from 150 degrees of roll">
<br><em>Recovery from 150° of roll in PX4 software in the loop (slow motion, 0.38×).</em>
</div>

## The control law

```math
\tau = \underbrace{\Omega \times J\Omega - J\hat{\Omega}R_e^{\top}\Omega_d + JR_e^{\top}\dot{\Omega}_d}_{\text{compensation and feedforward}}
\underbrace{ - k_3 q_e - k_4\tilde{\Omega}}_{\text{restoring and damping}}
\underbrace{ - k_1 \mathrm{diag}(|\tilde{\Omega}|) q_e - \kappa \tilde{\Omega}\sqrt{1-q_{0e}}}_{\text{shape the large-angle transient}}
```

The law itself is one short header:
[`QuatLipschitzAttitudeControl.hpp`](https://github.com/gfloresc/PX4-quaternion-attitude/blob/main/src/lib/quat_attitude_control/QuatLipschitzAttitudeControl.hpp).

```mermaid
flowchart LR
    P["Position control<br/>(stock PX4)"] -->|"desired attitude, thrust"| S{"MC_ATT_CTRL_SEL"}
    S -->|"0"| N["PX4 attitude + rate loops"]
    S -->|"1"| L["Lipschitz quaternion feedback<br/>(proposed)"]
    S -->|"2"| D["Quaternion PD"]
    S -->|"3"| Q["Fixed-time sliding mode"]
    N --> A["Control allocator"]
    L --> A
    D --> A
    Q --> A
    A --> M["Motors"]
    E["EKF2 + gyro"] --> S
    style L fill:#0b5fa5,color:#fff,stroke:#0b5fa5
```

The controller is a parameter, so it can be changed in flight.

## What it does

| Torque pulses: no chattering | Figure-eight, PX4 position control |
|:---:|:---:|
| <img src="docs/media/chattering.gif" width="390" alt="Torque of the proposed law and of the sliding mode"> | <img src="docs/media/figure_eight.gif" width="390" alt="Figure-eight trajectory"> |
| **200 g suspended load** | **Recovery from 150°, frame by frame** |
| <img src="docs/media/slung_load.gif" width="390" alt="Suspended load"> | <img src="docs/media/recovery_sequence.png" width="390" alt="Photo sequence of the recovery"> |

## Quick start

**1. Install** (Ubuntu 22.04). The clone brings PX4 and its submodules, so it takes a few minutes.

```bash
git clone --recursive https://github.com/gfloresc/quaternion-attitude-sitl.git
cd quaternion-attitude-sitl
bash PX4-Autopilot/Tools/setup/ubuntu.sh          # PX4 toolchain and Gazebo Harmonic
sudo apt install libgz-sim8-dev python3-gz-transport13 python3-gz-msgs10
pip install --user -r requirements.txt
```

**2. Fly it by hand.** Open QGroundControl, then

```bash
cd PX4-Autopilot && make px4_sitl gz_x500
```

and in the PX4 console:

```
commander takeoff
param set MC_ATT_CTRL_SEL 1      # proposed controller, in flight
param set MC_ATT_CTRL_SEL 0      # back to PX4
commander land
```

Without QGroundControl, run `param set NAV_DLL_ACT 0` first; otherwise PX4 refuses to arm.

**3. Or reproduce the paper**, from the root of the repository:

```bash
make test-law     # the C++ law against the Python reference
make px4          # PX4 SITL with the four controllers
make matrix       # every PX4 flight of the paper
make analysis     # metrics, tables and figures
```

A single flight:

```bash
python3 scenarios/run_s2.py --controller lipschitz --angle 120 --gui
python3 analysis/analyze_s2.py
```

## Real vehicle

> [!WARNING]
> The controller has been validated in simulation. The firmware below compiles for the Pixhawk 6X and 6C,
> but **it has not been flown on a real vehicle yet**. Read [`docs/HARDWARE.md`](docs/HARDWARE.md) first.

```bash
cd PX4-Autopilot
make px4_fmu-v6x_quatatt upload      # Pixhawk 6X  (px4_fmu-v6c_quatatt for the 6C)
```

The law works in N·m, so the inertia, the torque conversion and the gains belong to each vehicle. Describe yours in
a small YAML file and the calculator writes the parameters for QGroundControl:

```bash
cp hardware/vehicle_template.yaml hardware/my_vehicle.yaml       # edit it
python3 analysis/vehicle_params.py hardware/my_vehicle.yaml -o my_vehicle.params
```

The [guide](docs/HARDWARE.md) covers the bench checks, the first flight and how to return to the PX4 controller.

## Results

x500 in Gazebo, control at about 240 Hz. Every number, with its definition, is in [`report.md`](report.md).

| Test | Metric | **Proposed** | PX4 native | PD | Sliding mode |
|---|---|:---:|:---:|:---:|:---:|
| Hover, 0.6 N·m pulses | longest recovery [s] | **0.18** | 0.33 | 0.40 | 0.24 |
| | torque variation [N·m] | 24 | 25 | **7** | 380 |
| Recovery from 90° / 150°, mean of 5 flights | settling time [s] | 0.86 / 1.01 | **0.64 / 0.77** | 0.91 / 1.08 | 0.94 / 1.12 |
| | peak torque at 90° [N·m] | 1.30 | 1.85 | **1.04** | 1.15 |
| Figure-eight, 6 s | RMS attitude error | 0.053 | 0.109 | 0.050 | **0.033** |
| Aggressive reference | RMS attitude error | 0.028 | 0.390 | 0.096 | **0.007** |
| | torque variation [N·m] | **10** | 114 | 11 | 135 |

The native cascade is not subject to the 1.3 N·m limit of the other three. The sliding mode tracks more closely, with
13 times the torque variation. The proposed law has no integral action, so a constant torque leaves a small static
error that the position loop compensates.

## Repository

This is the only repository you need to clone. It uses a second one,
[`PX4-quaternion-attitude`](https://github.com/gfloresc/PX4-quaternion-attitude), which is PX4 v1.17.0 with the controller
built in. The clone command above downloads it into `PX4-Autopilot/`, and the same code runs in simulation and compiles
for a Pixhawk. It is kept apart because PX4 is a large project with its own license.

| Folder | Contents |
|---|---|
| [`PX4-Autopilot/`](https://github.com/gfloresc/PX4-quaternion-attitude) | PX4 v1.17.0 with the controllers (submodule) |
| [`px4_patch/`](px4_patch) | The same changes as patches, for another PX4 v1.17.0 tree |
| [`scenarios/`](scenarios) | Worlds, disturbances, gains and one script per experiment |
| [`analysis/`](analysis) | From flight logs to metrics, tables and figures; vehicle calculator |
| [`hardware/`](hardware), [`docs/`](docs) | Vehicle descriptions and the guide for a real vehicle |
| [`controllers/`](controllers), [`reference/`](reference) | Unit test of the law and its Python reference |
| [`video/`](video) | Scripts that build the video |
| [`report.md`](report.md) | Full technical report |

Tested with Ubuntu 22.04, Gazebo Sim 8.15, Python 3.10 and MAVSDK-Python 3.17. The figures need a LaTeX installation.
Flight logs are not stored here; `make matrix` generates them.

## Citation

```bibtex
@unpublished{FloresTorres2026,
  author = {Flores, Gerardo and Torres, Jorge},
  title  = {Fast Without Chattering: {Lipschitz} Quaternion Feedback for Exponential
            Attitude Regulation and Tracking Under Disturbances},
  note   = {Under review},
  year   = {2026}
}
```

Gerardo Flores, [RAPTOR Lab, Texas A&M International University](https://www.youtube.com/@raptorlab-lapyr) ·
Jorge Torres, Cinvestav-Zacatenco

MIT license, see [`LICENSE`](LICENSE). PX4 keeps its BSD 3-Clause license. The institutional logos are not covered by the license.
