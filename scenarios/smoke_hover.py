#!/usr/bin/env python3
"""Smoke test: take off, hover with the native controller, switch MC_ATT_CTRL_SEL in
flight to each requested controller, hover, land.  Prints the altitude/attitude
excursion while each controller is active.

Usage: python3 scenarios/smoke_hover.py [--sel 1 2 3] [--hold 10] [--alt 2.5]
"""
import argparse, asyncio, math, time
try:
    from mavsdk_grpc import System          # gRPC MAVSDK-Python (pip install mavsdk-grpc)
except ImportError:                           # legacy name, mavsdk<4
    from mavsdk import System


async def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--sel", type=int, nargs="+", default=[1])
    ap.add_argument("--hold", type=float, default=10.0)
    ap.add_argument("--alt", type=float, default=2.5)
    ap.add_argument("--url", default="udp://:14540")
    a = ap.parse_args()

    drone = System()
    await drone.connect(system_address=a.url)
    print("waiting for connection...")
    async for s in drone.core.connection_state():
        if s.is_connected:
            break
    print("waiting for global position / home...")
    async for h in drone.telemetry.health():
        if h.is_global_position_ok and h.is_home_position_ok:
            break

    await drone.param.set_param_int("MC_ATT_CTRL_SEL", 0)
    await drone.action.set_takeoff_altitude(a.alt)
    await drone.action.arm()
    await drone.action.takeoff()
    await asyncio.sleep(8)

    async def monitor(label, duration):
        t0 = time.time(); alts = []; tilts = []
        async for att in drone.telemetry.attitude_euler():
            tilts.append(math.hypot(att.roll_deg, att.pitch_deg))
            pos = None
            async for p in drone.telemetry.position():
                pos = p; break
            alts.append(pos.relative_altitude_m)
            if time.time() - t0 > duration:
                break
            await asyncio.sleep(0.1)
        print(f"[{label}] {len(alts)} samples: alt {min(alts):.2f}..{max(alts):.2f} m, "
              f"max tilt {max(tilts):.2f} deg, mean tilt {sum(tilts)/len(tilts):.2f} deg")

    await monitor("native sel=0", a.hold)
    for sel in a.sel:
        await drone.param.set_param_int("MC_ATT_CTRL_SEL", sel)
        print(f"set MC_ATT_CTRL_SEL={sel}")
        await monitor(f"sel={sel}", a.hold)

    await drone.param.set_param_int("MC_ATT_CTRL_SEL", 0)
    print("landing with native controller")
    await drone.action.land()
    async for in_air in drone.telemetry.in_air():
        if not in_air:
            break
    print("landed")


if __name__ == "__main__":
    asyncio.run(main())
