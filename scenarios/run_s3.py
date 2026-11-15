#!/usr/bin/env python3
"""S3: aggressive figure-eight tracking (SPEC Sec. 8, S3).

Lemniscate of Gerono in the horizontal plane, 4 m x 2 m (full width x full height),
period --period s, yaw following the velocity heading, at --alt m.  Offboard
position + velocity setpoints at 50 Hz (mc_pos_control is the outer loop for every
controller; only the attitude loop differs).  The amplitude ramps up during the
first lap, then --laps laps are recorded, then the amplitude ramps down.

Usage: python3 scenarios/run_s3.py --controller lipschitz --period 6 [--laps 3] [--alt 5]
Outputs: logs/s3/<controller>_T<period>.ulg, logs/s3/<controller>_T<period>_run.json (+ _ref.csv)
"""
import argparse, asyncio, csv, json, math, os, sys, time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import (ROOT, CONTROLLERS, SimSession, State, PositionNedYaw, VelocityNedYaw, connect,
                    apply_controller, controller_params, wait_state, offboard_takeoff, hold_position,
                    land_and_disarm, sim_sleep, log)


def lemniscate(tau, A, B, T):
    """x = A sin(w t), y = B sin(2 w t) (NED: x north, y east); returns p, v, a."""
    w = 2 * math.pi / T
    s, c = math.sin(w * tau), math.cos(w * tau)
    s2, c2 = math.sin(2 * w * tau), math.cos(2 * w * tau)
    p = (A * s, B * s2)
    v = (A * w * c, 2 * B * w * c2)
    a = (-A * w * w * s, -4 * B * w * w * s2)
    return p, v, a


# Outer-loop (position) gains for S3, identical for every controller: the stock x500 position
# loop (MPC_XY_P 0.95, MPC_XY_VEL_P_ACC 1.8) has a bandwidth below the 1 rad/s of the 6 s
# figure-eight and lags it by >1 m whatever the attitude loop does; this set tracks the
# figure closely enough that the attitude loops are actually exercised (SPEC Sec. 8:
# "standard PX4 position controller", same for all).  Documented in report.md.
OUTER_GAINS = {"MPC_XY_P": 1.6, "MPC_XY_VEL_P_ACC": 3.5, "MPC_XY_VEL_I_ACC": 0.8, "MPC_XY_VEL_D_ACC": 0.3,
               "MPC_ACC_HOR": 8.0, "MPC_ACC_HOR_MAX": 10.0, "MPC_XY_VEL_MAX": 10.0, "MPC_TILTMAX_AIR": 45.0}


async def fly(a, info, gz=None, out_dir=None, name=None):
    drone = await connect()
    await apply_controller(drone, a.controller, OUTER_GAINS if a.outer_gains else None)
    state = State(); task = asyncio.ensure_future(state.run(drone)); await wait_state(state)
    await offboard_takeoff(drone, state, a.alt, yaw_deg=None, settle_s=4.0)
    p0 = state.pos.position
    cx, cy, cz = p0.north_m, p0.east_m, p0.down_m
    A, B = 2.0, 1.0            # half-width, half-height: 4 m x 2 m figure
    T = a.period
    # yaw reference = heading of the (unscaled) trajectory velocity, rate-limited to
    # --yaw-rate deg/s: the lemniscate heading turns ~180 deg at each end within ~T/6, which
    # exceeds the yaw authority of every controller on the x500; the limiter is part of the
    # reference and identical for all controllers (see report.md)
    _, (vx0, vy0), _ = lemniscate(0.0, A, B, T)
    yaw0 = math.degrees(math.atan2(vy0, vx0))
    await drone.offboard.set_position_ned(PositionNedYaw(cx, cy, cz, yaw0))
    await sim_sleep(state, 3.0)   # align the heading before the figure starts
    t_ramp = T                 # one lap to ramp the amplitude up and down
    t_rec = a.laps * T
    t_total = 2 * t_ramp + t_rec
    rows = []
    if a.record and gz is not None:
        if a.camera == "follow":
            gz.follow_config(offset=(-4.5, -3.0, 1.8), tau=0.7)
        gz.start_recording(out_dir, name, cameras=(a.cam_name,))
        await sim_sleep(state, 1.0)
    t_start = state.t_sim                      # trajectory time base = simulation time
    info["t_wall_start"] = time.time()
    info["t_sim_start"] = t_start
    last_yaw = yaw0
    tau_prev = 0.0
    dt = 0.02
    while True:
        tau = state.t_sim - t_start
        if tau > t_total:
            break
        if tau < t_ramp:
            s = 0.5 - 0.5 * math.cos(math.pi * tau / t_ramp)
        elif tau < t_ramp + t_rec:
            s = 1.0
        else:
            s = 0.5 - 0.5 * math.cos(math.pi * (t_total - tau) / t_ramp)
        (px, py), (vx, vy), _ = lemniscate(tau, A * s, B * s, T)
        _, (vxu, vyu), _ = lemniscate(tau, A, B, T)          # unscaled: heading defined for s -> 0
        if a.yaw_mode == "heading":
            yaw_des = math.degrees(math.atan2(vyu, vxu))
            dyaw = (yaw_des - last_yaw + 180.0) % 360.0 - 180.0
            dt_sim = max(0.0, tau - tau_prev); tau_prev = tau
            step = a.yaw_rate * dt_sim
            last_yaw = (last_yaw + max(-step, min(step, dyaw)) + 180.0) % 360.0 - 180.0
        yaw = last_yaw
        await drone.offboard.set_position_velocity_ned(
            PositionNedYaw(cx + px, cy + py, cz, yaw), VelocityNedYaw(vx, vy, 0.0, 0.0))
        rows.append((tau, cx + px, cy + py, cz, vx, vy, yaw, s))
        await asyncio.sleep(dt)
    info["record_window_rel"] = [t_ramp, t_ramp + t_rec]
    info["t_sim_record"] = [t_start + t_ramp, t_start + t_ramp + t_rec]
    await drone.offboard.set_position_ned(PositionNedYaw(cx, cy, cz, yaw0))
    await sim_sleep(state, 3.0)
    if a.record and gz is not None:
        gz.stop_recording(cameras=(a.cam_name,))
    log(f"figure-eight done ({a.laps} laps, T={T}s)")
    await land_and_disarm(drone, state)
    task.cancel()
    return rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--controller", required=True, choices=CONTROLLERS)
    ap.add_argument("--period", type=float, default=6.0)
    ap.add_argument("--laps", type=int, default=3)
    ap.add_argument("--alt", type=float, default=5.0)
    ap.add_argument("--yaw-rate", type=float, default=60.0, help="rate limit of the yaw reference [deg/s] (heading mode)")
    ap.add_argument("--no-outer-gains", dest="outer_gains", action="store_false", help="keep the stock x500 position-loop gains")
    ap.add_argument("--yaw-mode", default="heading", choices=["heading", "hold"], help="yaw along the velocity heading (rate-limited) or held constant")
    ap.add_argument("--world", default="quat_att")
    ap.add_argument("--tag", default="")
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--record", action="store_true", help="record the tripod/follow cameras (uses the <world>_cam world)")
    ap.add_argument("--camera", default="follow", choices=["follow", "top"], help="recording camera: eased follow rig, or the fixed high view (whole figure in frame)")
    ap.add_argument("--outdir", default="s3", help="logs/<outdir>")
    a = ap.parse_args()
    a.cam_name = "follow" if a.camera == "follow" else "tripod"
    if a.record and not a.world.endswith(("_follow", "_top")):
        a.world += "_follow" if a.camera == "follow" else "_top"
    name = f"{a.controller}_T{int(round(a.period))}" + ("_yawhold" if a.yaw_mode == "hold" else "") + (f"_{a.tag}" if a.tag else "")
    out = ROOT / "logs" / a.outdir; out.mkdir(parents=True, exist_ok=True)
    sim = SimSession(world=a.world, headless=not a.gui, boot_params=controller_params(a.controller, OUTER_GAINS if a.outer_gains else None))
    info = {"scenario": "s3", "controller": a.controller, "period": a.period, "laps": a.laps, "alt": a.alt, "size_m": [4.0, 2.0], "yaw_rate_limit_deg_s": a.yaw_rate, "yaw_mode": a.yaw_mode, "outer_gains": OUTER_GAINS if a.outer_gains else {}}
    if a.camera == "top":   # pose (x y z roll pitch yaw, gz ENU) and horizontal FOV of the fixed camera of quat_att_top.sdf
        info["camera"] = {"pose": [-5.0, 0.0, 11.0, 0.0, 0.876, 0.0], "hfov": 1.0}
    sim.start(out / f"{name}_sim")
    gz = None
    if a.record:
        from common import GzLink
        gz = GzLink(world=a.world)
    rows = []
    try:
        rows = asyncio.run(fly(a, info, gz, out, name))
    except BaseException as e:
        import traceback; traceback.print_exc()
        info["error"] = repr(e)
        log("RUN FAILED:", repr(e))
    finally:
        ulg = sim.stop(out / f"{name}.ulg")
        info["ulog"] = str(ulg)
        info["recordings"] = gz.recordings if gz else []
        with open(out / f"{name}_ref.csv", "w", newline="") as f:
            w = csv.writer(f); w.writerow(["t_rel", "x", "y", "z", "vx", "vy", "yaw_deg", "amp_scale"]); w.writerows(rows)
        json.dump(info, open(out / f"{name}_run.json", "w"), indent=2, default=str)
        log("done:", name); sys.stdout.flush(); os._exit(0)


if __name__ == "__main__":
    main()
