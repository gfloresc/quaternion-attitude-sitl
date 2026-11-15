#!/usr/bin/env python3
"""S6: slung load.  The x500 carries a 0.2 kg ball on a 0.6 m cable hinged under its centre of
mass (scenarios/models_slung/x500, same PX4 airframe as the x500).  After take-off the vehicle
moves --dist m north and back along a smooth (cosine) profile, which makes the load swing; the
attitude controller under test tracks the attitude setpoint of the (identical) PX4 position loop.

Usage: python3 scenarios/run_s6.py --controller lipschitz_ff1 [--record]
Outputs: logs/s6/<controller>.ulg, logs/s6/<controller>_run.json
"""
import argparse, asyncio, json, math, os, sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import (ROOT, CONTROLLERS, SimSession, GzLink, State, PositionNedYaw, connect, apply_controller, controller_params,
                    wait_state, offboard_takeoff, hold_position, land_and_disarm, sim_sleep, log)
from common import VelocityNedYaw

MOVE, HOLD = 2.5, 4.5    # s: duration of each move, and of the hold after it


def profile(t, dist):
    """north position and velocity [m, m/s] at time t of: hold 2 s, move out, hold, move back, hold."""
    def ramp(u):   # 0 -> 1 over MOVE s, cosine
        u = min(1.0, max(0.0, u / MOVE))
        return 0.5 * (1 - math.cos(math.pi * u)), (0.5 * math.pi / MOVE * math.sin(math.pi * u) if 0 < u < 1 else 0.0)
    a, va = ramp(t - 2.0); b, vb = ramp(t - 2.0 - MOVE - HOLD)
    return dist * (a - b), dist * (va - vb)


async def fly(a, gz, info, out_dir, name):
    drone = await connect()
    await apply_controller(drone, a.controller)
    state = State()
    task = asyncio.ensure_future(state.run(drone))
    await wait_state(state)
    await offboard_takeoff(drone, state, a.alt, yaw_deg=None, settle_s=4.0, strict=False)   # the load swings: altitude-only settle
    await hold_position(drone, state, 8.0)
    yaw = state.att.yaw_deg; p0 = state.pos.position
    if a.record:
        gz.start_recording(out_dir, name)
        await sim_sleep(state, 1.5)
    T = 2.0 + 2 * (MOVE + HOLD)
    t0 = state.t_sim; info["t_sim_start"] = t0; info["duration"] = T
    while state.t_sim - t0 < T:
        n, vn = profile(state.t_sim - t0, a.dist)
        await drone.offboard.set_position_velocity_ned(PositionNedYaw(p0.north_m + n, p0.east_m, p0.down_m, yaw), VelocityNedYaw(vn, 0.0, 0.0, yaw))
        await asyncio.sleep(0.02)
    await drone.offboard.set_position_ned(PositionNedYaw(p0.north_m, p0.east_m, p0.down_m, yaw))
    await sim_sleep(state, 1.5)
    if a.record:
        gz.stop_recording()
    await land_and_disarm(drone, state)
    task.cancel()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--controller", required=True, choices=CONTROLLERS)
    ap.add_argument("--alt", type=float, default=2.5)
    ap.add_argument("--dist", type=float, default=2.0)
    ap.add_argument("--tag", default="")
    ap.add_argument("--record", action="store_true")
    a = ap.parse_args()
    world = "quat_att_cam" if a.record else "quat_att"
    name = a.controller + (f"_{a.tag}" if a.tag else "")
    out = ROOT / "logs" / "s6"; out.mkdir(parents=True, exist_ok=True)
    sim = SimSession(world=world, boot_params=controller_params(a.controller), models_dir=ROOT / "scenarios" / "models_slung")
    info = {"scenario": "s6", "controller": a.controller, "alt": a.alt, "dist": a.dist, "payload_kg": 0.2, "cable_m": 0.6, "move_s": MOVE, "hold_s": HOLD}
    sim.start(out / f"{name}_sim")
    gz = GzLink(world=world)
    try:
        asyncio.run(fly(a, gz, info, out, name))
    except BaseException as e:
        import traceback; traceback.print_exc()
        info["error"] = repr(e)
        log("RUN FAILED:", repr(e))
    finally:
        ulg = sim.stop(out / f"{name}.ulg")
        info["ulog"] = str(ulg); info["recordings"] = gz.recordings
        json.dump(info, open(out / f"{name}_run.json", "w"), indent=2, default=str)
        log("done:", name)
        sys.stdout.flush()
        os._exit(0)


if __name__ == "__main__":
    main()
