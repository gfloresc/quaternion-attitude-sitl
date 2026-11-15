"""Shared plumbing for the SITL scenarios.

- SimSession: starts Gazebo (server only, our world with the BodyTorqueSchedule
  plugin) and PX4 SITL in standalone mode, finds the ULog of the run, stops both.
- GzLink: gz-transport helpers (disturbance schedule, applied-wrench recording,
  real-time factor, set_pose).
- MAVSDK helpers: connect, apply parameter sets from gains.yaml, offboard take-off
  and hover until settled.

Everything is driven from the repository root; paths are resolved relative to it.
"""
from __future__ import annotations

import os
# The system gz-msgs Python bindings were generated for protobuf 3.12 while the user-site
# protobuf pulled in by MAVSDK is newer: force the pure-Python protobuf implementation so
# both coexist in one interpreter (message rates here are low).
os.environ.setdefault("PROTOCOL_BUFFERS_PYTHON_IMPLEMENTATION", "python")
# gz-transport discovery: stay on loopback (no multicast route needed)
os.environ.setdefault("GZ_IP", "127.0.0.1")

import asyncio, csv, glob, math, shutil, subprocess, sys, time, threading
from pathlib import Path

import yaml

try:
    from mavsdk_grpc import System
    from mavsdk_grpc.offboard import Attitude, OffboardError, PositionNedYaw, VelocityNedYaw
except ImportError:  # legacy name, mavsdk<4
    from mavsdk import System
    from mavsdk.offboard import Attitude, OffboardError, PositionNedYaw, VelocityNedYaw

ROOT = Path(__file__).resolve().parents[1]
PX4_DIR = Path(os.environ.get("PX4_DIR", ROOT / "PX4-Autopilot"))
BUILD = PX4_DIR / "build" / "px4_sitl_default"
WORLDS = ROOT / "scenarios" / "worlds"
GAINS = yaml.safe_load(open(ROOT / "scenarios" / "gains.yaml"))
CONTROLLERS = list(GAINS["controllers"].keys())


def log(*a):
    print(time.strftime("[%H:%M:%S]"), *a, flush=True)


# ─────────────────────────────── simulation lifecycle ───────────────────────────────
class SimSession:
    def __init__(self, world: str = "quat_att", model: str = "x500", headless: bool = True,
                 gz_extra: list[str] | None = None, speed: float = 1.0, boot_params: dict | None = None,
                 models_dir: Path | None = None):
        self.world = world
        self.boot_params = boot_params or {}
        self.model = model
        self.headless = headless
        self.gz_extra = gz_extra or []
        self.speed = speed
        self.gz = None
        self.px4 = None
        self.t_start = time.time()
        self.env = dict(os.environ)
        self.env["GZ_SIM_SYSTEM_PLUGIN_PATH"] = str(BUILD / "src/modules/simulation/gz_plugins") + ":" + \
            self.env.get("GZ_SIM_SYSTEM_PLUGIN_PATH", "")
        MODELS = ROOT / "scenarios" / "models"   # project models (x500_wind*), outside the PX4-gazebo-models submodule
        self.env["GZ_SIM_RESOURCE_PATH"] = f"{PX4_DIR}/Tools/simulation/gz/models:{MODELS}:{WORLDS}:" + \
            self.env.get("GZ_SIM_RESOURCE_PATH", "")
        # PX4 spawns file://${PX4_GZ_MODELS}/<model>/model.sdf: point it at the directory holding the model
        self.env["PX4_GZ_MODELS"] = str(MODELS if (MODELS / model).exists() else PX4_DIR / "Tools/simulation/gz/models")
        if models_dir is not None:   # a variant of a stock model under its stock name (e.g. models_slung/x500): same PX4 airframe
            self.env["PX4_GZ_MODELS"] = str(models_dir)
        self.env["GZ_SIM_SERVER_CONFIG_PATH"] = str(PX4_DIR / "src/modules/simulation/gz_bridge/server.config")
        self.env["GZ_IP"] = "127.0.0.1"

    @staticmethod
    def kill_stale():
        # bracket trick: the pattern never matches the pkill command line itself
        subprocess.run(["pkill", "-f", "[b]uild/px4_sitl_default/bin/px4"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        subprocess.run(["pkill", "-f", "[g]z sim --verbose"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        subprocess.run(["pkill", "-f", "[g]z sim -g"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        # a mavsdk_server left by an aborted run keeps UDP 14540 bound ("Address in use")
        subprocess.run(["pkill", "-f", "[m]avsdk/bin/mavsdk_server"], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        time.sleep(1.0)

    def start(self, log_dir: Path):
        self.kill_stale()
        log_dir.mkdir(parents=True, exist_ok=True)
        world_file = WORLDS / f"{self.world}.sdf"
        assert world_file.exists(), world_file
        cmd = ["gz", "sim", "--verbose=1", "-r", "-s", str(world_file)] + self.gz_extra
        self.gz_log = open(log_dir / "gz_server.log", "w")
        self.gz = subprocess.Popen(cmd, env=self.env, stdout=self.gz_log, stderr=subprocess.STDOUT)
        self._wait_topic(f"/world/{self.world}/clock", 60)
        if not self.headless:
            subprocess.Popen(["gz", "sim", "-g"], env=self.env, stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)
        env = dict(self.env)
        env.update(PX4_SIM_MODEL=f"gz_{self.model}", PX4_GZ_STANDALONE="1", PX4_GZ_WORLD=self.world,
                   HEADLESS="1", PX4_GZ_MODEL_POSE="0,0,0.3,0,0,0")
        if self.speed != 1.0:
            env["PX4_SIM_SPEED_FACTOR"] = str(self.speed)
        # parameters applied by rcS at boot (before the logger starts): export PX4_PARAM_<name>=<value>
        for k, v in self.boot_params.items():
            env[f"PX4_PARAM_{k}"] = str(v)
        # -d: no interactive pxh shell (with stdin closed it prints its prompt in a busy loop, ~1 GB per run)
        self.px4_log = open(log_dir / "px4.log", "w")
        self.px4 = subprocess.Popen([str(BUILD / "bin/px4"), "-d"], cwd=BUILD / "rootfs", env=env,
                                    stdin=subprocess.DEVNULL, stdout=self.px4_log, stderr=subprocess.STDOUT)
        self.t_start = time.time()
        log(f"gz world '{self.world}' and PX4 ({self.model}) started")

    def _wait_topic(self, topic: str, timeout: float):
        t0 = time.time()
        while time.time() - t0 < timeout:
            out = subprocess.run(["gz", "topic", "-l"], env=self.env, capture_output=True, text=True).stdout
            if topic in out.split():
                return
            time.sleep(0.5)
        raise RuntimeError(f"gz topic {topic} not available after {timeout}s")

    def newest_ulog(self) -> Path | None:
        files = sorted(glob.glob(str(BUILD / "rootfs/log/*/*.ulg")), key=os.path.getmtime)
        files = [f for f in files if os.path.getmtime(f) >= self.t_start - 5]
        return Path(files[-1]) if files else None

    def stop(self, ulog_dest: Path | None = None):
        if self.px4 and self.px4.poll() is None:
            self.px4.terminate()
            try:
                self.px4.wait(15)
            except subprocess.TimeoutExpired:
                self.px4.kill()
        time.sleep(1.0)
        if self.gz and self.gz.poll() is None:
            self.gz.terminate()
            try:
                self.gz.wait(15)
            except subprocess.TimeoutExpired:
                self.gz.kill()
        self.kill_stale()
        src = self.newest_ulog()
        if ulog_dest and src:
            ulog_dest.parent.mkdir(parents=True, exist_ok=True)
            shutil.copy2(src, ulog_dest)
            log(f"ULog -> {ulog_dest} ({os.path.getsize(src)/1e6:.1f} MB)")
            return ulog_dest
        return src


# ─────────────────────────────── gz transport helpers ───────────────────────────────
class GzLink:
    def __init__(self, world: str = "quat_att", prefix: str = "/quat_att/disturbance"):
        from gz.transport13 import Node
        from gz.msgs10.float_v_pb2 import Float_V
        from gz.msgs10.empty_pb2 import Empty
        from gz.msgs10.wrench_pb2 import Wrench
        self._Float_V, self._Empty, self._Wrench = Float_V, Empty, Wrench
        self.world, self.prefix = world, prefix
        self.node = Node()
        self.sched_pub = self.node.advertise(prefix + "/schedule", Float_V)
        self.stop_pub = self.node.advertise(prefix + "/stop", Empty)
        self._rows = []
        self._lock = threading.Lock()
        self.node.subscribe(Wrench, prefix + "/applied", self._on_applied)
        from gz.msgs10.world_stats_pb2 import WorldStatistics
        self._sim_time = None
        self.node.subscribe(WorldStatistics, f"/world/{world}/stats", self._on_stats)
        self.recordings = []
        time.sleep(0.5)  # discovery

    def _on_stats(self, msg):
        self._sim_time = msg.sim_time.sec + msg.sim_time.nsec * 1e-9

    def sim_time(self):
        return self._sim_time

    def start_recording(self, out_dir: Path, name: str, cameras=("tripod",)):
        """Start the gz CameraVideoRecorder of the recording world (one camera per world:
        'tripod' in quat_att_cam, 'follow' in quat_att_follow); remembers the sim time."""
        out_dir.mkdir(parents=True, exist_ok=True)
        for cam in cameras:
            fn = str((out_dir / f"{name}_{cam}.mp4").resolve())
            for attempt in range(3):
                if self.record(True, fn, service=f"/video/{cam}/record"):
                    self.recordings.append(dict(camera=cam, file=fn, t_sim_start=self.sim_time(), t_wall_start=time.time()))
                    break
                time.sleep(0.5)

    def stop_recording(self, cameras=("tripod",)):
        for cam in cameras:
            for attempt in range(3):
                if self.record(False, service=f"/video/{cam}/record"):
                    break
                time.sleep(0.5)
        for r in self.recordings:
            r.setdefault("t_sim_stop", self.sim_time())

    def _on_applied(self, msg):
        t = msg.header.stamp.sec + msg.header.stamp.nsec * 1e-9
        with self._lock:
            self._rows.append((t, msg.torque.x, msg.torque.y, msg.torque.z, msg.force.x, msg.force.y, msg.force.z))

    def publish_schedule(self, schedule: dict):
        m = self._Float_V()
        m.data.extend([float(x) for x in schedule.get("bias", [0, 0, 0])])
        pulses = schedule.get("pulses", [])
        m.data.append(float(len(pulses)))
        for p in pulses:
            t0 = float(p["start"]); t1 = t0 + float(p["duration"])
            m.data.extend([t0, t1, *[float(x) for x in p["torque"]]])
        if "payload" in schedule:  # S4: emulated point mass at a body offset
            pl = schedule["payload"]
            m.data.extend([float(pl["attach"]), float(pl.get("detach", 1e9)), float(pl["mass_kg"]), *[float(x) for x in pl["offset_frd"]]])
        ok = self.sched_pub.publish(m)
        log(f"disturbance schedule published ({len(pulses)} pulses, bias {schedule.get('bias')}) ok={ok}")

    def stop_schedule(self):
        self.stop_pub.publish(self._Empty())

    def save_applied(self, path: Path):
        with self._lock:
            rows = list(self._rows)
        path.parent.mkdir(parents=True, exist_ok=True)
        with open(path, "w", newline="") as f:
            w = csv.writer(f); w.writerow(["t_sim", "tau_x", "tau_y", "tau_z", "f_x", "f_y", "f_z"]); w.writerows(rows)
        log(f"applied wrench: {len(rows)} samples -> {path}")
        return len(rows)

    def set_rtf(self, factor: float):
        from gz.msgs10.physics_pb2 import Physics
        from gz.msgs10.boolean_pb2 import Boolean
        req = Physics(); req.real_time_factor = factor
        ok, rep = self.node.request(f"/world/{self.world}/set_physics", req, Physics, Boolean, 5000)
        log(f"set_physics rtf={factor}: {ok and rep.data}")

    def record(self, start: bool, filename: str = "", service: str = "/video/tripod/record", fmt: str = "mp4"):
        """Start/stop the gz CameraVideoRecorder of the recording camera (video worlds)."""
        from gz.msgs10.video_record_pb2 import VideoRecord
        from gz.msgs10.boolean_pb2 import Boolean
        req = VideoRecord(); req.start = start; req.stop = not start; req.format = fmt; req.save_filename = filename
        ok, rep = self.node.request(service, req, VideoRecord, Boolean, 5000)
        log(f"video record {'start' if start else 'stop'} {filename}: {ok and rep.data}")
        return ok and rep.data

    def follow_config(self, offset=None, tau=None, orbit_rate=None, prefix="/video/follow"):
        """Configure the FollowCamera rig of the quat_att_follow world."""
        from gz.msgs10.vector3d_pb2 import Vector3d
        from gz.msgs10.double_pb2 import Double
        if offset is not None:
            pub = self.node.advertise(prefix + "/offset", Vector3d); time.sleep(0.3)
            m = Vector3d(); m.x, m.y, m.z = offset; pub.publish(m)
        if tau is not None:
            pub = self.node.advertise(prefix + "/tau", Double); time.sleep(0.3)
            m = Double(); m.data = float(tau); pub.publish(m)
        if orbit_rate is not None:
            pub = self.node.advertise(prefix + "/orbit_rate", Double); time.sleep(0.3)
            m = Double(); m.data = float(orbit_rate); pub.publish(m)
        log(f"follow camera: offset {offset} tau {tau} orbit {orbit_rate}")

    def set_pose(self, name: str, xyz, quat_wxyz):
        from gz.msgs10.pose_pb2 import Pose
        from gz.msgs10.boolean_pb2 import Boolean
        req = Pose(); req.name = name
        req.position.x, req.position.y, req.position.z = xyz
        req.orientation.w, req.orientation.x, req.orientation.y, req.orientation.z = quat_wxyz
        ok, rep = self.node.request(f"/world/{self.world}/set_pose", req, Pose, Boolean, 5000)
        return ok and rep.data


# ─────────────────────────────── MAVSDK helpers ───────────────────────────────
async def connect(url: str = "udpin://0.0.0.0:14540", timeout: float = 120) -> System:
    drone = System()
    await drone.connect(system_address=url)
    t0 = time.time()
    async for s in drone.core.connection_state():
        if s.is_connected:
            break
        if time.time() - t0 > timeout:
            raise TimeoutError("no MAVLink connection")
    log("MAVLink connected; waiting for EKF/home ...")
    async for h in drone.telemetry.health():
        if h.is_global_position_ok and h.is_home_position_ok and h.is_local_position_ok:
            break
        if time.time() - t0 > timeout:
            raise TimeoutError("vehicle not ready")
    return drone


async def set_params(drone: System, params: dict):
    for k, v in params.items():
        if isinstance(v, int):
            await drone.param.set_param_int(k, v)
        else:
            await drone.param.set_param_float(k, float(v))


def controller_params(controller: str, overrides: dict | None = None) -> dict:
    params = dict(GAINS["common"])
    params.update(GAINS["controllers"][controller])
    if overrides:
        params.update(overrides)
    return params


async def apply_controller(drone: System, controller: str, overrides: dict | None = None):
    params = dict(GAINS["common"])
    params.update(GAINS["controllers"][controller])
    if overrides:
        params.update(overrides)
    await set_params(drone, params)
    log(f"controller '{controller}': {len(params)} parameters set")
    return params


class State:
    """Latest telemetry kept by background tasks."""

    def __init__(self):
        self.pos = None       # PositionVelocityNed
        self.att = None       # EulerAngle
        self.q = None         # Quaternion
        self.rates = None     # AngularVelocityBody
        self.in_air = False
        self.armed = False
        self.t_sim = None     # PX4 time [s] = Gazebo sim time (lockstep), from odometry.time_usec

    async def run(self, drone: System):
        async def pos():
            async for p in drone.telemetry.position_velocity_ned():
                self.pos = p

        async def att():
            async for a in drone.telemetry.attitude_euler():
                self.att = a

        async def quat():
            async for q in drone.telemetry.attitude_quaternion():
                self.q = q

        async def rates():
            async for r in drone.telemetry.attitude_angular_velocity_body():
                self.rates = r

        async def air():
            async for v in drone.telemetry.in_air():
                self.in_air = v

        async def armed():
            async for v in drone.telemetry.armed():
                self.armed = v

        async def odom():
            async for o in drone.telemetry.odometry():
                self.t_sim = o.time_usec * 1e-6

        await asyncio.gather(pos(), att(), quat(), rates(), air(), armed(), odom())

    @property
    def speed(self):
        v = self.pos.velocity
        return math.sqrt(v.north_m_s ** 2 + v.east_m_s ** 2 + v.down_m_s ** 2)

    @property
    def tilt_deg(self):
        return math.hypot(self.att.roll_deg, self.att.pitch_deg)

    @property
    def rate_norm(self):
        r = self.rates
        return math.sqrt(r.roll_rad_s ** 2 + r.pitch_rad_s ** 2 + r.yaw_rad_s ** 2)


async def wait_state(state: State, timeout: float = 30):
    t0 = time.time()
    while state.pos is None or state.att is None or state.rates is None or state.q is None or state.t_sim is None:
        await asyncio.sleep(0.1)
        if time.time() - t0 > timeout:
            raise TimeoutError("telemetry not flowing")


async def sim_sleep(state: State, seconds: float, poll: float = 0.02, wall_factor: float = 6.0):
    """Sleep `seconds` of *simulation* time (robust to a real-time factor below 1 while the
    cameras render); gives up after wall_factor x seconds of wall time."""
    t0 = state.t_sim; w0 = time.time()
    while state.t_sim - t0 < seconds:
        await asyncio.sleep(poll)
        if time.time() - w0 > max(5.0, wall_factor * seconds):
            log(f"sim_sleep: wall timeout ({seconds} s sim took > {wall_factor}x)")
            break


async def offboard_takeoff(drone: System, state: State, alt: float, yaw_deg: float | None = None,
                           settle_s: float = 3.0, timeout: float = 60.0, strict: bool = True):
    """Arm, start offboard with a position setpoint straight above the pad, climb to alt
    [m, positive up] and wait until speed < 0.15 m/s and tilt < 1 deg for settle_s.
    yaw_deg None keeps the current heading (the gz model spawns facing east = NED yaw 90 deg)."""
    if yaw_deg is None:
        yaw_deg = state.att.yaw_deg
    sp = PositionNedYaw(0.0, 0.0, -alt, yaw_deg)
    await drone.offboard.set_position_ned(PositionNedYaw(0.0, 0.0, 0.0, yaw_deg))
    # arming can be rejected for a few seconds after boot (GCS link / EKF checks): retry
    t0 = time.time(); last = None
    while True:
        try:
            await drone.action.arm()
            break
        except Exception as e:  # ActionError
            last = e
            if time.time() - t0 > 30:
                raise RuntimeError(f"arming failed for 30 s: {last}")
            await asyncio.sleep(1.0)
    try:
        await drone.offboard.start()
    except OffboardError as e:
        raise RuntimeError(f"offboard start failed: {e._result.result}")
    await drone.offboard.set_position_ned(sp)
    t0 = state.t_sim; t_ok = None   # simulation time: robust to a real-time factor < 1 while recording
    while True:
        await asyncio.sleep(0.1)
        err = abs(-state.pos.position.down_m - alt)
        # strict: still air (speed, tilt); non-strict (wind runs): altitude only
        # tilt bound is loose (5 deg): the EKF attitude carries a ~1-2 deg bias from the gz IMU bias model
        ok = (err < 0.15 and state.speed < 0.15 and state.tilt_deg < 5.0) if strict else (err < 0.5)
        if ok and t_ok is None:
            t_ok = state.t_sim
        if not ok:
            t_ok = None
        if t_ok and state.t_sim - t_ok > settle_s:
            break
        if state.t_sim - t0 > timeout:
            raise TimeoutError(f"takeoff/settle timeout (alt err {err:.2f}, speed {state.speed:.2f}, tilt {state.tilt_deg:.2f})")
    log(f"hover settled at {-state.pos.position.down_m:.2f} m")


async def hold_position(drone: System, state: State, seconds: float, yaw_deg: float | None = None):
    p = state.pos.position
    yaw = state.att.yaw_deg if yaw_deg is None else yaw_deg
    await drone.offboard.set_position_ned(PositionNedYaw(p.north_m, p.east_m, p.down_m, yaw))
    await sim_sleep(state, seconds)


async def land_and_disarm(drone: System, state: State, timeout: float = 240.0):
    try:
        await drone.offboard.stop()
    except OffboardError:
        pass
    await drone.action.land()
    t0 = time.time()
    while state.in_air or state.armed:
        await asyncio.sleep(0.5)
        if time.time() - t0 > timeout:
            log("landing timeout; forcing disarm")
            try:
                await drone.action.kill()
            except Exception:
                pass
            break
    log("landed and disarmed")


def run_dir(scenario: str, controller: str, tag: str = "") -> Path:
    d = ROOT / "logs" / scenario
    d.mkdir(parents=True, exist_ok=True)
    return d


def run_name(controller: str, tag: str = "") -> str:
    return controller + (f"_{tag}" if tag else "")
