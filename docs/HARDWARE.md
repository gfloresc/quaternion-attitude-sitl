# Flying the controller on a real vehicle

**Status.** The controller has flown only in simulation (PX4 SITL, Gazebo x500). The firmware compiles and fits in the
flash of the Pixhawk 6X and 6C, but nobody has flown it on hardware yet. Treat this guide as a test plan, not as a
proven procedure. Fly in an open area or a net, away from people, with a pilot on the sticks and a tested kill switch.

## Before you start

- The vehicle already flies well with the stock PX4 controller, in Stabilized and Position modes.
- It is a conventional multirotor. VTOL vehicles are not supported.
- You can read and change parameters in flight with QGroundControl.
- The kill switch works, and you have tested it.

## 1. Build and flash

The ARM compiler is installed by `Tools/setup/ubuntu.sh`.

```bash
cd PX4-Autopilot
make px4_fmu-v6x_quatatt upload      # Pixhawk 6X
make px4_fmu-v6c_quatatt upload      # Pixhawk 6C
```

These targets remove the fixed-wing and VTOL modules to make room in the flash. For another board, copy
`boards/px4/fmu-v6c/quatatt.px4board` into its folder and build `px4_<board>_quatatt`.

`MC_ATT_CTRL_SEL` is 0 by default: after flashing, the vehicle flies with the PX4 controller.

## 2. Compute the parameters of your vehicle

The firmware defaults are those of the simulated x500. **Do not fly another vehicle with them.** Measure and fill in
[`hardware/vehicle_template.yaml`](../hardware/vehicle_template.yaml):

| Quantity | How to get it |
|---|---|
| Mass | Scale, with battery and payload |
| Inertia | CAD model, or a bifilar pendulum test |
| Maximum thrust per motor | Motor data sheet for your propeller and battery, or a thrust stand |
| Rotor positions, torque ratio | The values of `CA_ROTORi_PX`, `_PY`, `_KM` on the vehicle; check them against the real geometry |

```bash
python3 analysis/vehicle_params.py hardware/my_vehicle.yaml -o my_vehicle.params
```

Load the file in QGroundControl (*Parameters > Tools > Load from file*) and check the values. The script

- reproduces the PX4 allocator and finds how many N·m correspond to one unit of normalized torque (`MC_QA_TRQ_*`);
- limits the torque to 60 % of what the motors can give in roll and pitch at hover (`MC_QL_TAU_MAX`);
- scales the gains of the paper with the roll inertia, which keeps the time constants of the simulated vehicle;
- turns the feedforward off (`MC_QA_FF_MODE = 0`) for the first flight.

To check the script, `hardware/x500_sitl.yaml` must return 3.354, 5.418 and 0.672 N·m per unit.

## 3. Check it in simulation

```bash
make px4 && python3 scenarios/run_handover.py
```

The test changes the controller four times in hover and fails if the torque stops during a change.

## 4. Bench test, propellers off

1. Remove the propellers and power the vehicle. Select Stabilized mode, sticks centred.
2. Set `MC_ATT_CTRL_SEL = 1`.
3. In the MAVLink console run `listener quat_att_control_status`. `controller` must be 1 and `active` True.
4. Tilt the vehicle by hand and read `torque_nm` again. The torque must oppose the motion:

| Motion | Expected sign |
|---|---|
| Right side down | `torque_nm[0]` negative |
| Nose up | `torque_nm[1]` negative |
| Quick turn to the right | `torque_nm[2]` negative while it turns |

5. Run `work_queue status` and `perf` and check that the rate loop keeps its frequency.
6. Set `MC_ATT_CTRL_SEL = 0`; the console must no longer show `active: True`.

If any sign is wrong, stop.

## 5. First flight

1. Take off with `MC_ATT_CTRL_SEL = 0` and hover in Position mode at 3 m or more, in calm air.
2. Set `MC_ATT_CTRL_SEL = 1` and hover for about ten seconds.
3. Set it back to 0 and land.
4. Read the log before going on: `quat_att_control_status` has the error, the torque in N·m and the saturation flag.
   `saturated` should be rare in hover, and `torque_nm` should not oscillate.
5. Then try small steps, and later `MC_QA_FF_MODE = 1`.

**To return to PX4** set `MC_ATT_CTRL_SEL = 0`. The native controller takes over at the next sample. It also takes over
if the selected module stops for 300 ms, and in modes without attitude control, such as Acro. The kill switch and the
failsafes of PX4 do not change.

## Things to know

- **No integral action.** An off-centre battery or a bent arm leaves a constant tilt error. Position mode compensates
  for it; in Stabilized mode you will see a slow drift.
- **`MC_QA_FF_MODE = 2` is noisy with the PX4 position controller**, because it differentiates the setpoint twice. Use 0 or 1.
- **`MC_QA_REF_MODE` must be 0.** Mode 1 flies the aggressive reference of the paper: ±90° of yaw and ±45° of pitch.
- **Do not fly the sliding mode (`MC_ATT_CTRL_SEL = 3`) on a real vehicle.** It is a baseline for the simulations, and its
  torque switches continuously.
- **The torque conversion is exact only at hover** and does not follow the battery voltage (`MC_BAT_SCALE_EN` has no
  effect). In simulation the real torque was within about 20 % of the command.
- **Actuator delay limits the gains.** If you see fast oscillations, return to PX4 and lower all the `MC_QL_*` gains
  together. If the response is slow, raise them in small steps.
- **Yaw is weak.** `MC_QA_TAU_MAX_Y` keeps the yaw command within what the motors can give.

## Parameters

| Parameter | Meaning |
|---|---|
| `MC_ATT_CTRL_SEL` | 0 PX4, 1 proposed, 2 PD, 3 sliding mode |
| `MC_QL_K1`, `K3`, `K4`, `KAPPA` | Gains of the law |
| `MC_QL_TAU_MAX`, `MC_QA_TAU_MAX_Y` | Torque limits [N·m] |
| `MC_QA_JXX`, `JYY`, `JZZ` | Inertia [kg·m²] |
| `MC_QA_TRQ_R`, `P`, `Y` | N·m per unit of normalized torque |
| `MC_QA_FF_MODE` | Feedforward: 0 none, 1 desired rate, 2 desired rate and acceleration |
