#!/usr/bin/env python3
"""S1: hover at 2 m under the body-torque disturbance schedule (SPEC Sec. 8, S1).

Usage: python3 scenarios/run_s1.py --controller lipschitz [--schedule scenarios/disturbance.yaml]
                                   [--alt 2] [--world quat_att] [--gui]
Outputs: logs/s1/<controller>.ulg, logs/s1/<controller>_wrench.csv, logs/s1/<controller>_run.json
"""
import argparse, asyncio, json, os, sys, time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import (ROOT, CONTROLLERS, SimSession, GzLink, State, connect, apply_controller, controller_params,
                    wait_state, offboard_takeoff, hold_position, land_and_disarm, sim_sleep, log)
import yaml


async def fly(a, gz: GzLink, info: dict, out_dir=None, name=None):
    drone = await connect()
    params = await apply_controller(drone, a.controller)
    info["params"] = params
    state = State()
    task = asyncio.ensure_future(state.run(drone))
    await wait_state(state)
    sched = yaml.safe_load(open(a.schedule))
    await offboard_takeoff(drone, state, a.alt, yaw_deg=None, settle_s=4.0, strict=sched.get("settle_strict", True))
    # hover 3 s clean, then the schedule
    await hold_position(drone, state, 3.0)
    if a.record:
        gz.start_recording(out_dir, name)
        await sim_sleep(state, 2.0)
    info["t_wall_schedule"] = time.time()
    info["t_sim_schedule_approx"] = state.t_sim
    gz.publish_schedule(sched)
    await sim_sleep(state, float(sched.get("duration", 20.0)) + 1.0)
    gz.stop_schedule()
    await sim_sleep(state, 2.0)
    if a.record:
        gz.stop_recording()
    await land_and_disarm(drone, state)
    task.cancel()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--controller", required=True, choices=CONTROLLERS)
    ap.add_argument("--schedule", default=str(ROOT / "scenarios/disturbance.yaml"))
    ap.add_argument("--alt", type=float, default=2.0)
    ap.add_argument("--world", default="quat_att")
    ap.add_argument("--model", default="x500", help="gz model / PX4 airframe suffix (x500, x500_wind)")
    ap.add_argument("--tag", default="")
    ap.add_argument("--outdir", default="s1", help="logs/<outdir>")
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--record", action="store_true", help="record the tripod/follow cameras (uses the <world>_cam world)")
    a = ap.parse_args()
    if a.record and not a.world.endswith("_cam"):
        a.world += "_cam"

    name = a.controller + (f"_{a.tag}" if a.tag else "")
    out = ROOT / "logs" / a.outdir
    out.mkdir(parents=True, exist_ok=True)
    sim = SimSession(world=a.world, model=a.model, headless=not a.gui, boot_params=controller_params(a.controller))
    info = {"scenario": "s1", "controller": a.controller, "schedule": a.schedule, "alt": a.alt, "world": a.world, "model": a.model}
    sim.start(out / f"{name}_sim")
    gz = GzLink(world=a.world)
    try:
        asyncio.run(fly(a, gz, info, out, name))
    except BaseException as e:
        import traceback; traceback.print_exc()
        info["error"] = repr(e)
        log("RUN FAILED:", repr(e))
    finally:
        gz.save_applied(out / f"{name}_wrench.csv")
        ulg = sim.stop(out / f"{name}.ulg")
        info["ulog"] = str(ulg)
        info["recordings"] = gz.recordings
        json.dump(info, open(out / f"{name}_run.json", "w"), indent=2, default=str)
        log("done:", name)
        sys.stdout.flush()
        os._exit(0)  # gz-transport threads would keep the interpreter alive


if __name__ == "__main__":
    main()
