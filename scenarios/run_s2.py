#!/usr/bin/env python3
"""S2: large-angle recovery (SPEC Sec. 8, S2), setpoint-step variant.

Sequence (offboard):
  1. climb to --alt and hover until settled;
  2. ATTAIN: command the attitude setpoint roll = --angle with thrust = hover and hold
     until the roll error is < 4 deg and |rates| < 0.3 rad/s (or --attain-max s);
  3. RECOVER: step the setpoint to level (same yaw, thrust = hover) and hold --recover s;
     this is the regulation experiment of Theorem 1; (delta, rho) are the state at the step;
  4. back to position hold at the current position, brake, land.

The step instant is recovered from the ULog (vehicle_attitude_setpoint.q_d jump);
the run JSON stores the wall-clock and the telemetry state at the step as a cross-check.

Usage: python3 scenarios/run_s2.py --controller lipschitz --angle 90 [--alt 50] [--thrust 0.728]
Outputs: logs/s2/<controller>_<angle>.ulg, logs/s2/<controller>_<angle>_run.json
"""
import argparse, asyncio, json, math, os, sys, time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import (ROOT, CONTROLLERS, GAINS, SimSession, State, Attitude, PositionNedYaw, connect,
                    apply_controller, controller_params, wait_state, offboard_takeoff, hold_position,
                    land_and_disarm, sim_sleep, log)


async def fly(a, info: dict, gz=None, out_dir=None, name=None):
    drone = await connect()
    await apply_controller(drone, a.controller, a.overrides)
    state = State()
    task = asyncio.ensure_future(state.run(drone))
    await wait_state(state)
    await offboard_takeoff(drone, state, a.alt, yaw_deg=None, settle_s=4.0)
    await hold_position(drone, state, 2.0)
    yaw = state.att.yaw_deg
    z0 = -state.pos.position.down_m

    # 2. attain the initial angle with the PX4 native cascade (fast, rate-limited, not part of
    #    the experiment); the controller under test takes over at the step.
    sel = GAINS["controllers"][a.controller]["MC_ATT_CTRL_SEL"]
    await drone.param.set_param_int("MC_ATT_CTRL_SEL", 0)
    if a.record and gz is not None:
        gz.follow_config(offset=tuple(a.follow_offset), tau=a.follow_tau)   # fast rig: the vehicle falls at up to 10 m/s
        gz.start_recording(out_dir, name, cameras=("follow",))
        await sim_sleep(state, 1.0)
    # low thrust while tilting: at 90 deg the thrust is horizontal and would otherwise give
    # ~12 m/s^2 of lateral acceleration (the fall is g regardless of thrust)
    sp_att = Attitude(a.angle, 0.0, yaw, a.attain_thrust)
    await drone.offboard.set_attitude(sp_att)
    t0 = state.t_sim
    while True:
        await asyncio.sleep(0.02)
        roll_err = abs(state.att.roll_deg - a.angle)
        el = state.t_sim - t0
        if (roll_err < 5.0 and state.rate_norm < 0.3 and el > 0.4) or (el > a.attain_max):
            break
    info["attain_s"] = state.t_sim - t0
    await drone.param.set_param_int("MC_ATT_CTRL_SEL", sel)
    await sim_sleep(state, 0.15)  # let the selected module take over while the setpoint is still the angle
    info["state_at_step"] = dict(roll_deg=state.att.roll_deg, pitch_deg=state.att.pitch_deg, yaw_deg=state.att.yaw_deg,
                                 rates_rad_s=[state.rates.roll_rad_s, state.rates.pitch_rad_s, state.rates.yaw_rad_s],
                                 alt_m=-state.pos.position.down_m, q_wxyz=[state.q.w, state.q.x, state.q.y, state.q.z])
    # 3. recover to level
    info["t_wall_step"] = time.time()
    info["t_sim_step_approx"] = state.t_sim
    await drone.offboard.set_attitude(Attitude(0.0, 0.0, yaw, a.thrust))
    alt_min = -state.pos.position.down_m
    t0 = state.t_sim
    while state.t_sim - t0 < a.recover:
        await asyncio.sleep(0.02)
        alt_min = min(alt_min, -state.pos.position.down_m)
    info["alt_before_step_m"] = z0
    info["alt_min_m"] = alt_min
    info["state_after_recover"] = dict(roll_deg=state.att.roll_deg, pitch_deg=state.att.pitch_deg,
                                       alt_m=-state.pos.position.down_m, speed=state.speed)
    log(f"step: roll {info['state_at_step']['roll_deg']:.1f} deg, |rates| {math.sqrt(sum(x*x for x in info['state_at_step']['rates_rad_s'])):.2f} rad/s;"
        f" after {a.recover}s: roll {state.att.roll_deg:.1f} deg, alt {alt_min:.1f} m (min) from {z0:.1f} m")
    # 4. arrest the descent at full thrust (level attitude), then position hold
    await drone.offboard.set_attitude(Attitude(0.0, 0.0, yaw, 1.0))
    t0 = state.t_sim
    while state.pos.velocity.down_m_s > 1.0 and state.t_sim - t0 < 6.0:
        await asyncio.sleep(0.02)
    info["alt_after_brake_m"] = -state.pos.position.down_m
    if a.record and gz is not None:
        gz.stop_recording(cameras=("follow",))
    p = state.pos.position
    await drone.offboard.set_position_ned(PositionNedYaw(p.north_m, p.east_m, p.down_m, yaw))
    await sim_sleep(state, 6.0)
    await land_and_disarm(drone, state, timeout=120)
    task.cancel()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--controller", required=True, choices=CONTROLLERS)
    ap.add_argument("--angle", type=float, default=90.0, help="initial roll angle [deg]")
    ap.add_argument("--alt", type=float, default=50.0)
    ap.add_argument("--thrust", type=float, default=0.728, help="normalized hover thrust during the maneuver")
    ap.add_argument("--attain-max", type=float, default=1.0)
    ap.add_argument("--attain-thrust", type=float, default=0.25, help="normalized thrust while tilting to the initial angle")
    ap.add_argument("--recover", type=float, default=1.5)
    ap.add_argument("--world", default="quat_att")
    ap.add_argument("--tag", default="")
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--speed", type=float, default=1.0, help="simulation real-time factor (lockstep; tuning runs only)")
    ap.add_argument("--record", action="store_true", help="record the tripod/follow cameras (uses the <world>_cam world)")
    ap.add_argument("--override", nargs="*", default=[], help="PARAM=value overrides of gains.yaml (tuning)")
    ap.add_argument("--follow-tau", type=float, default=0.15, help="time constant of the follow camera [s]; 0.04 keeps the falling vehicle centred")
    ap.add_argument("--follow-offset", type=float, nargs=3, default=[-9.0, -6.0, 1.0], help="follow camera offset from the vehicle, world frame [m]; closer for the paper photo sequence")
    ap.add_argument("--outdir", default="s2", help="logs/<outdir>")
    a = ap.parse_args()
    if a.record and not a.world.endswith("_follow"):
        a.world += "_follow"   # the tripod cannot frame a 20 m fall from 50 m; eased follow rig instead
    a.overrides = {}
    for kv in a.override:
        k, v = kv.split("="); a.overrides[k] = float(v) if ("." in v or "e" in v.lower()) else int(v)

    name = f"{a.controller}_{int(round(a.angle))}" + (f"_{a.tag}" if a.tag else "")
    out = ROOT / "logs" / a.outdir
    out.mkdir(parents=True, exist_ok=True)
    sim = SimSession(world=a.world, headless=not a.gui, speed=a.speed, boot_params=controller_params(a.controller, a.overrides))
    info = {"scenario": "s2", "controller": a.controller, "angle_deg": a.angle, "alt": a.alt, "thrust": a.thrust,
            "overrides": a.overrides, "speed": a.speed}
    sim.start(out / f"{name}_sim")
    gz = None
    if a.record:
        from common import GzLink
        gz = GzLink(world=a.world)
    try:
        asyncio.run(fly(a, info, gz, out, name))
    except BaseException as e:
        import traceback; traceback.print_exc()
        info["error"] = repr(e)
        log("RUN FAILED:", repr(e))
    finally:
        ulg = sim.stop(out / f"{name}.ulg")
        info["ulog"] = str(ulg)
        info["recordings"] = gz.recordings if gz else []
        json.dump(info, open(out / f"{name}_run.json", "w"), indent=2, default=str)
        log("done:", name)
        sys.stdout.flush()
        os._exit(0)


if __name__ == "__main__":
    main()
