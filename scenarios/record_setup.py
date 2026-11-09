#!/usr/bin/env python3
"""Setup shot for the video: hover at 2.5 m with the proposed controller while the follow
camera orbits the vehicle (eased), ~20 s of recording; also saves a still frame used as the
background of the formula overlay.

Usage: python3 scenarios/record_setup.py [--duration 20]
Outputs: logs/setup/setup_orbit_follow.mp4, logs/setup/setup_orbit_run.json, video/shots/static_x500.png
"""
import argparse, asyncio, json, os, subprocess, sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import (ROOT, SimSession, GzLink, State, connect, apply_controller, controller_params,
                    wait_state, offboard_takeoff, hold_position, land_and_disarm, sim_sleep, log)


async def fly(a, gz, info):
    drone = await connect()
    await apply_controller(drone, "lipschitz")
    state = State(); task = asyncio.ensure_future(state.run(drone)); await wait_state(state)
    await offboard_takeoff(drone, state, a.alt, yaw_deg=None, settle_s=3.0)
    gz.follow_config(offset=(-5.0, -3.0, 2.0), tau=0.8, orbit_rate=0.3)
    await sim_sleep(state, 2.0)
    gz.start_recording(ROOT / "logs/setup", "setup_orbit", cameras=("follow",))
    await hold_position(drone, state, a.duration)
    gz.stop_recording(cameras=("follow",))
    gz.follow_config(orbit_rate=0.0)
    await land_and_disarm(drone, state)
    task.cancel()


def main():
    ap = argparse.ArgumentParser(); ap.add_argument("--duration", type=float, default=20.0); ap.add_argument("--alt", type=float, default=2.5)
    a = ap.parse_args()
    out = ROOT / "logs/setup"; out.mkdir(parents=True, exist_ok=True)
    sim = SimSession(world="quat_att_follow", boot_params=controller_params("lipschitz"))
    info = {"scenario": "setup"}
    sim.start(out / "setup_orbit_sim")
    gz = GzLink(world="quat_att_follow")
    try:
        asyncio.run(fly(a, gz, info))
    except BaseException as e:
        import traceback; traceback.print_exc(); info["error"] = repr(e)
    finally:
        sim.stop(out / "setup_orbit.ulg")
        info["recordings"] = gz.recordings
        json.dump(info, open(out / "setup_orbit_run.json", "w"), indent=2, default=str)
        if gz.recordings:
            import imageio_ffmpeg
            (ROOT / "video/shots").mkdir(parents=True, exist_ok=True)
            subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), "-y", "-loglevel", "error", "-ss", "3", "-i", gz.recordings[0]["file"],
                            "-frames:v", "1", str(ROOT / "video/shots/static_x500.png")])
        log("done: setup"); sys.stdout.flush(); os._exit(0)


if __name__ == "__main__":
    main()
