#!/usr/bin/env python3
"""S5: analytic attitude tracking (the tracking experiment of the paper, Theorem 2).

The reference is the paper's: yaw psi = A sin(om t) then pitch theta = A/2 sin(2 om t)
(A = pi/2, om = 1.6 rad/s), on top of the hover attitude.  For the custom modules the
reference is generated inside the module (MC_QA_REF_MODE = 1) with the exact Omega_d and
dOmega_d/dt, so the feedforward of Eq. (43) is exact.  For the PX4 native cascade the
same Q_d(t) is streamed as an offboard attitude setpoint at 50 Hz (it has no feedforward).

The position is not controlled during the maneuver (attitude experiment): the runner only
closes a slow altitude loop on the thrust (same for every controller), so the vehicle
drifts horizontally; the run starts at --alt and returns to position hold afterwards.

Usage: python3 scenarios/run_s5.py --controller lipschitz [--periods 3] [--amp 1.5708] [--om 1.6]
Outputs: logs/s5/<controller>.ulg, logs/s5/<controller>_run.json
"""
import argparse, asyncio, json, math, os, sys, time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import (ROOT, CONTROLLERS, GAINS, SimSession, State, Attitude, PositionNedYaw, connect,
                    apply_controller, controller_params, wait_state, offboard_takeoff, hold_position,
                    land_and_disarm, sim_sleep, log)

HOVER = 0.728


def thrust_cmd(state, z_ref):
    """Slow altitude loop on the collective thrust with tilt compensation (identical for all controllers)."""
    q = state.q
    cos_tilt = 1.0 - 2.0 * (q.x * q.x + q.y * q.y)
    z = -state.pos.position.down_m; vz = -state.pos.velocity.down_m_s
    u = (HOVER + 0.06 * (z_ref - z) - 0.10 * vz) / max(cos_tilt, 0.6)
    return min(0.92, max(0.3, u))


async def fly(a, info: dict, gz=None, out_dir=None, name=None):
    drone = await connect()
    await apply_controller(drone, a.controller, a.overrides)
    await drone.param.set_param_int("MC_QA_REF_MODE", 0)
    await drone.param.set_param_float("MC_QA_REF_A", a.amp)
    await drone.param.set_param_float("MC_QA_REF_OM", a.om)
    state = State()
    task = asyncio.ensure_future(state.run(drone))
    await wait_state(state)
    await offboard_takeoff(drone, state, a.alt, yaw_deg=None, settle_s=4.0)
    await hold_position(drone, state, 2.0)
    yaw = state.att.yaw_deg
    z_ref = -state.pos.position.down_m
    native = GAINS["controllers"][a.controller]["MC_ATT_CTRL_SEL"] == 0
    if a.record and gz is not None:
        gz.follow_config(offset=(-5.0, -3.5, 1.2), tau=0.15)
        gz.start_recording(out_dir, name, cameras=("follow",))
        await sim_sleep(state, 1.0)

    async def stream(duration, ref_t0=None):
        t0 = state.t_sim
        while state.t_sim - t0 < duration:
            th = thrust_cmd(state, z_ref)
            if ref_t0 is not None:   # native: stream the analytic attitude (ZYX Euler of Q0*Qz*Qy is exact)
                t = state.t_sim - ref_t0
                psi = a.amp * math.sin(a.om * t); theta = 0.5 * a.amp * math.sin(2 * a.om * t)
                yw = (yaw + math.degrees(psi) + 180.0) % 360.0 - 180.0
                await drone.offboard.set_attitude(Attitude(0.0, math.degrees(theta), yw, th))
            else:
                await drone.offboard.set_attitude(Attitude(0.0, 0.0, yaw, th))
            await asyncio.sleep(0.02)

    await stream(1.5)                               # level attitude under the controller under test
    T = a.periods * 2 * math.pi / a.om
    info["t_sim_start_approx"] = state.t_sim; info["duration"] = T
    if native:
        await stream(T, ref_t0=state.t_sim)
    else:
        await drone.param.set_param_int("MC_QA_REF_MODE", 1)
        await stream(T)
        await drone.param.set_param_int("MC_QA_REF_MODE", 0)
    info["state_at_end"] = dict(alt_m=-state.pos.position.down_m, speed=state.speed,
                                north=state.pos.position.north_m, east=state.pos.position.east_m)
    log(f"reference done: alt {-state.pos.position.down_m:.1f} m (ref {z_ref:.1f}), speed {state.speed:.1f} m/s")
    await stream(2.0)
    if a.record and gz is not None:
        gz.stop_recording(cameras=("follow",))
    p = state.pos.position
    await drone.offboard.set_position_ned(PositionNedYaw(p.north_m, p.east_m, p.down_m, yaw))
    await sim_sleep(state, 8.0)
    await land_and_disarm(drone, state, timeout=180)
    task.cancel()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--controller", required=True, choices=CONTROLLERS)
    ap.add_argument("--alt", type=float, default=40.0)
    ap.add_argument("--periods", type=float, default=3.0)
    ap.add_argument("--amp", type=float, default=math.pi / 2, help="reference amplitude A [rad] (paper: pi/2)")
    ap.add_argument("--om", type=float, default=1.6, help="reference angular frequency [rad/s] (paper: 1.6)")
    ap.add_argument("--world", default="quat_att")
    ap.add_argument("--tag", default="")
    ap.add_argument("--gui", action="store_true")
    ap.add_argument("--record", action="store_true")
    ap.add_argument("--override", nargs="*", default=[], help="PARAM=value overrides of gains.yaml")
    a = ap.parse_args()
    if a.record and not a.world.endswith("_follow"):
        a.world += "_follow"
    a.overrides = {}
    for kv in a.override:
        k, v = kv.split("="); a.overrides[k] = float(v) if ("." in v or "e" in v.lower()) else int(v)
    name = a.controller + (f"_{a.tag}" if a.tag else "")
    out = ROOT / "logs" / "s5"
    out.mkdir(parents=True, exist_ok=True)
    sim = SimSession(world=a.world, headless=not a.gui, boot_params=controller_params(a.controller, a.overrides))
    info = {"scenario": "s5", "controller": a.controller, "alt": a.alt, "amp": a.amp, "om": a.om,
            "periods": a.periods, "overrides": a.overrides}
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
