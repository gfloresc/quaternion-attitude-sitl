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

Usage: python3 scenarios/run_s2.py --controller lipschitz --angle 90 [--alt 15] [--thrust 0.728]
Outputs: logs/s2/<controller>_<angle>.ulg, logs/s2/<controller>_<angle>_run.json
"""
import argparse, asyncio, json, math, os, sys, time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import (ROOT, CONTROLLERS, SimSession, State, Attitude, PositionNedYaw, connect,
                    apply_controller, controller_params, wait_state, offboard_takeoff, hold_position,
                    land_and_disarm, log)


async def fly(a, info: dict):
    drone = await connect()
    await apply_controller(drone, a.controller)
    state = State()
    task = asyncio.ensure_future(state.run(drone))
    await wait_state(state)
    await offboard_takeoff(drone, state, a.alt, yaw_deg=0.0, settle_s=4.0)
    await hold_position(drone, state, 2.0, yaw_deg=0.0)
    yaw = state.att.yaw_deg
    z0 = -state.pos.position.down_m

    # 2. attain the initial angle
    sp_att = Attitude(a.angle, 0.0, yaw, a.thrust)
    await drone.offboard.set_attitude(sp_att)
    t0 = time.time()
    while True:
        await asyncio.sleep(0.02)
        roll_err = abs(state.att.roll_deg - a.angle)
        if (roll_err < 4.0 and state.rate_norm < 0.3) or (time.time() - t0 > a.attain_max):
            break
    info["attain_s"] = time.time() - t0
    info["state_at_step"] = dict(roll_deg=state.att.roll_deg, pitch_deg=state.att.pitch_deg, yaw_deg=state.att.yaw_deg,
                                 rates_rad_s=[state.rates.roll_rad_s, state.rates.pitch_rad_s, state.rates.yaw_rad_s],
                                 alt_m=-state.pos.position.down_m, q_wxyz=[state.q.w, state.q.x, state.q.y, state.q.z])
    # 3. recover to level
    info["t_wall_step"] = time.time()
    await drone.offboard.set_attitude(Attitude(0.0, 0.0, yaw, a.thrust))
    alt_min = -state.pos.position.down_m
    t0 = time.time()
    while time.time() - t0 < a.recover:
        await asyncio.sleep(0.02)
        alt_min = min(alt_min, -state.pos.position.down_m)
    info["alt_before_step_m"] = z0
    info["alt_min_m"] = alt_min
    info["state_after_recover"] = dict(roll_deg=state.att.roll_deg, pitch_deg=state.att.pitch_deg,
                                       alt_m=-state.pos.position.down_m, speed=state.speed)
    log(f"step: roll {info['state_at_step']['roll_deg']:.1f} deg, |rates| {math.sqrt(sum(x*x for x in info['state_at_step']['rates_rad_s'])):.2f} rad/s;"
        f" after {a.recover}s: roll {state.att.roll_deg:.1f} deg, alt {alt_min:.1f} m (min) from {z0:.1f} m")
    # 4. brake and hold
    p = state.pos.position
    await drone.offboard.set_position_ned(PositionNedYaw(p.north_m, p.east_m, p.down_m, yaw))
    await asyncio.sleep(6.0)
    await land_and_disarm(drone, state, timeout=120)
    task.cancel()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--controller", required=True, choices=CONTROLLERS)
    ap.add_argument("--angle", type=float, default=90.0, help="initial roll angle [deg]")
    ap.add_argument("--alt", type=float, default=15.0)
    ap.add_argument("--thrust", type=float, default=0.728, help="normalized hover thrust during the maneuver")
    ap.add_argument("--attain-max", type=float, default=2.0)
    ap.add_argument("--recover", type=float, default=4.0)
    ap.add_argument("--world", default="quat_att")
    ap.add_argument("--tag", default="")
    ap.add_argument("--gui", action="store_true")
    a = ap.parse_args()

    name = f"{a.controller}_{int(round(a.angle))}" + (f"_{a.tag}" if a.tag else "")
    out = ROOT / "logs" / "s2"
    out.mkdir(parents=True, exist_ok=True)
    sim = SimSession(world=a.world, headless=not a.gui, boot_params=controller_params(a.controller))
    info = {"scenario": "s2", "controller": a.controller, "angle_deg": a.angle, "alt": a.alt, "thrust": a.thrust}
    sim.start(out / f"{name}_sim")
    try:
        asyncio.run(fly(a, info))
    finally:
        ulg = sim.stop(out / f"{name}.ulg")
        info["ulog"] = str(ulg)
        json.dump(info, open(out / f"{name}_run.json", "w"), indent=2, default=str)
        log("done:", name)
        sys.stdout.flush()
        os._exit(0)


if __name__ == "__main__":
    main()
