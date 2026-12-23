#!/usr/bin/env python3
"""In-flight hand-over test: native -> selected controller -> native, twice, in hover.

Checks from the ULog that the torque never stops when the controller is changed: the
longest gap between two vehicle_torque_setpoint samples around each switch, and the largest
tilt in the second that follows. Run it before trying a new build on a real vehicle.

Usage: python3 scenarios/run_handover.py [--controller lipschitz] [--alt 3] [--gui]
"""
import argparse, asyncio, os, sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from common import (ROOT, CONTROLLERS, SimSession, State, connect, controller_params, wait_state,
                    offboard_takeoff, hold_position, land_and_disarm, log)


async def fly(a, sel):
    drone = await connect()
    state = State(); task = asyncio.ensure_future(state.run(drone))
    await wait_state(state)
    await offboard_takeoff(drone, state, a.alt, yaw_deg=None, settle_s=3.0)
    for value in (sel, 0, sel, 0):
        await drone.param.set_param_int("MC_ATT_CTRL_SEL", value)
        log(f"MC_ATT_CTRL_SEL = {value}")
        await hold_position(drone, state, 5.0)
    await land_and_disarm(drone, state)
    task.cancel()


def check(ulg: Path) -> bool:
    import numpy as np
    from pyulog import ULog
    u = ULog(str(ulg))
    d = {x.name: x.data for x in u.data_list if x.multi_id == 0}
    t = d["vehicle_torque_setpoint"]["timestamp"] * 1e-6
    st = d["quat_att_control_status"]; ts = st["timestamp"] * 1e-6
    att = d["vehicle_attitude"]; ta = att["timestamp"] * 1e-6
    tilt = np.degrees(np.arccos(np.clip(1 - 2 * (att["q[1]"] ** 2 + att["q[2]"] ** 2), -1, 1)))
    ok = True; seen = 0
    for p in u.changed_parameters:
        if p[1] != "MC_ATT_CTRL_SEL":
            continue
        tc = p[0] * 1e-6; seen += 1
        w = t[(t > tc - 0.2) & (t < tc + 1.0)]
        gap = np.diff(w).max() * 1e3
        m = (ta > tc) & (ta < tc + 1.0)
        after = st["active"][(ts > tc + 0.1) & (ts < tc + 1.0)]
        active = bool(len(after) and after.any())
        good = gap < 20.0 and active == (p[2] != 0) and tilt[m].max() < 10.0
        ok &= bool(good)
        print(f"t = {tc:7.2f} s  MC_ATT_CTRL_SEL -> {p[2]}:  longest torque gap {gap:5.1f} ms, "
              f"max tilt {tilt[m].max():4.1f} deg, external active {active}  {'ok' if good else 'FAIL'}")
    ok &= seen >= 4
    print("hand-over test", "PASSED" if ok else "FAILED", f"({seen} switches)")
    return ok


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--controller", default="lipschitz", choices=[c for c in CONTROLLERS if c != "native"])
    ap.add_argument("--alt", type=float, default=3.0)
    ap.add_argument("--gui", action="store_true")
    a = ap.parse_args()
    params = controller_params(a.controller); sel = params["MC_ATT_CTRL_SEL"]; params["MC_ATT_CTRL_SEL"] = 0
    sim = SimSession(world="quat_att", model="x500", headless=not a.gui, boot_params=params)
    out = ROOT / "logs" / "handover"
    sim.start(out / f"{a.controller}_sim"); done = False
    try:
        asyncio.run(fly(a, sel)); done = True
    except BaseException as e:
        log("RUN FAILED:", repr(e))
    finally:
        ulg = sim.stop(out / f"{a.controller}.ulg")
    ok = done and check(ulg)
    sys.stdout.flush(); os._exit(0 if ok else 1)


if __name__ == "__main__":
    main()
