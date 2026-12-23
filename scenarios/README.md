# Scenarios

All runners start their own Gazebo server (world from `worlds/`) and PX4 SITL in
standalone mode, fly the scenario through MAVSDK (offboard), copy the ULog to `logs/` and
exit. One SITL at a time. Parameters come from `gains.yaml` (applied at boot through
`PX4_PARAM_*` and again over MAVLink).

| Script | Scenario | Outputs in `logs/<s>/` |
|---|---|---|
| `run_s1.py --controller C` | S1 hover + `disturbance.yaml` schedule | `C.ulg`, `C_wrench.csv`, `C_run.json` |
| `run_s2.py --controller C --angle A` | S2 large-angle recovery (native attains A, C recovers) | `C_A.ulg`, `C_A_run.json` |
| `run_s2_rep.py` | S2 repeated until every case has five flights with a clean start (Table IV of the paper) | `s2_rep/C_A_rK.ulg`, `s2_rep/runs.log` |
| `run_s3.py --controller C --period T` | S3 figure-eight 4 m x 2 m, yaw along velocity | `C_TT.ulg`, `C_TT_ref.csv`, `C_TT_run.json` |
| `run_s4.py --controller C` | S4 payload shift (`payload.yaml`, emulated) | as S1 |
| `run_s6.py --controller C` | S6 slung load (0.2 kg on a 0.6 m cable, `models_slung/x500`), 2 m out and back | `logs/s6/C.ulg` |
| `run_s5.py --controller C` | S5 analytic tracking reference of the paper, exact `Ω_d`, `dΩ_d` generated in the module (`MC_QA_REF_MODE = 1`) | `logs/s5/C.ulg` |
| `run_all.py [--record] [--force]` | the whole matrix | |
| `tune_s2.py pd|ftsmc` | baseline tuning grid on S2 at 90° | `logs/s2/*_tune*.ulg`, `tuning_*.json` |
| `record_setup.py` | orbit shot for the video | `logs/setup/` |
| `smoke_hover.py` | quick hover test switching controllers in flight | |
| `run_handover.py [--controller C]` | in-flight hand-over test: PX4 to C and back, twice; checks the torque gap | `logs/handover/C.ulg` |

`--record` switches to the `*_cam` (tripod) or `*_follow` (follow rig) world and records
the camera with `gz::sim::systems::CameraVideoRecorder` (30 fps, sim time) into
`logs/<s>/<run>_{tripod,follow}.mp4`, with the sim-time stamps in the run JSON.

Controllers: `native`, `lipschitz` (proposed), `pd`, `ftsmc`, `ftsmc_bl` (boundary layer).

Worlds: `quat_att.sdf` = PX4 `default.sdf` + explicit default systems + `BodyTorqueSchedule`;
`quat_att_wind.sdf` adds `WindEffects` (the x500 links have `enable_wind` false in the stock
model, so wind acts only if a model with `enable_wind` true is used); `quat_att_cam.sdf` /
`quat_att_follow.sdf` add the recording cameras, a landing pad, a grid and sky.
