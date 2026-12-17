"""Rumi controller: joint-space control of the 12 MX-64 motors, calibration, safety checks and motions.

Angles follow the URDF (radians, URDF axes and zero). Calibration maps them to motor counts:

    q   = direction * wrap(raw - zero_raw) / (gear_ratio * 4096 / 2pi)
    raw = session_zero + direction * q * gear_ratio * 4096 / 2pi

wrap() takes the shortest way around the encoder, so a joint whose zero sits near the motor's
0/360 degree point (e.g. a zero at 0.97 deg) still reads correctly. A motor in single-turn
position mode cannot drive across that point, so goals are clamped to its position limits
(never sent "the long way round") and torque is refused while such a joint sits past the
point. Extended position (multi-turn) mode removes the restriction: Motors tab -> Setup.

Overload protection. Every cycle reads each motor's output (Present PWM in % of its PWM limit on
Protocol 2.0, Present Load on Protocol 1.0). An MX-64 trips with an overload error after a while at
full output, so a powered joint that stays above settings['effort_stop'] % for settings['effort_time']
seconds is handled as a fault before that happens. Faults (also: a motor that lost torque or stopped
answering, overheating, low supply) are handled once when they appear, by settings['fault_action']:
'lie_down' (default) lowers the body along the stand footprint to the 'rest' pose and then switches
torque off, 'hold' stops the motion and holds, 'release' switches torque off at once.
"""
from __future__ import annotations

import bisect
import collections
import math
import threading
import time

from .config import JOINT_ORDER, RobotConfig, save_calibration
from .dxl import (BROADCAST_ID, COUNTS_PER_REV, MX64_MODELS, TABLES, DxlBus, DxlError, list_ports, model_name,
                  ftdi_latency_ms)
from .kinematics import LEG_TITLES, TrotGait, QuadrupedKinematics

TWO_PI = 2.0 * math.pi
DEG = 180.0 / math.pi
FAULT_ACTIONS = ("lie_down", "hold", "release")
DEFAULT_SETTINGS = {
    "max_speed": 3.0,             # rad/s, joint command rate limit
    "profile_speed": 5.0,         # rad/s, motor profile velocity (set at torque on)
    "temp_warn": 65, "temp_stop": 75,          # °C
    "volt_warn": 10.8, "volt_stop": 9.8,       # V (stop: after 0.3 s below)
    "limit_tolerance_deg": 10.0,  # a reading this far outside the URDF range refuses torque
    "effort_warn": 70.0,          # % of the motor's maximum output: warning
    "effort_stop": 90.0,          # ... held for effort_time seconds: fault (before the motor's own overload trip)
    "effort_time": 0.5,
    "fault_action": "lie_down",   # lie_down | hold | release
}
SETTING_RANGES = {"max_speed": (0.2, 7.0), "profile_speed": (0.2, 7.0), "temp_warn": (30, 80), "temp_stop": (30, 80),
                  "volt_warn": (6.0, 16.0), "volt_stop": (6.0, 16.0), "limit_tolerance_deg": (0.0, 45.0),
                  "effort_warn": (10.0, 100.0), "effort_stop": (10.0, 100.0), "effort_time": (0.1, 5.0)}


class RobotError(RuntimeError):
    pass


def wrap_counts(x):
    return (x + 2048) % 4096 - 2048


def _deg(rad):
    return rad * DEG


class Joint:
    def __init__(self, name, urdf_joint, cal):
        self.name = name
        self.leg = name[:2]
        self.part = name.split("_")[1]
        self.lower = urdf_joint.lower if urdf_joint.lower is not None else -math.pi
        self.upper = urdf_joint.upper if urdf_joint.upper is not None else math.pi
        self.cal = cal
        self.reset_live()

    def reset_live(self):
        self.online = False
        self.info = {}
        self.model = self.firmware = None
        self.raw = self.q = self.dq = self.goal_raw = None
        self.current_a = self.load_pct = self.voltage = self.temperature = None
        self.effort = None      # % of the maximum output (P2: Present PWM / PWM Limit, P1: |Present Load|)
        self.torque_limit = None  # P1 only: 0 after an alarm shutdown
        self.torque = False
        self.moving = False
        self.led = 0
        self.error = 0          # P2: hardware error status, P1: status error bits
        self.alert = False
        self.misses = 0
        self.updated = 0.0

    @property
    def id(self):
        return self.cal.dxl_id

    @property
    def counts_per_rad(self):
        return self.cal.gear_ratio * COUNTS_PER_REV / TWO_PI

    @property
    def turn_mode(self):
        return self.info.get("turn_mode")

    def q_of(self, raw):
        return self.cal.direction * wrap_counts(raw - self.cal.zero_raw) / self.counts_per_rad

    def raw_of(self, q, raw_now):
        session_zero = raw_now - wrap_counts(raw_now - self.cal.zero_raw)
        return session_zero + self.cal.direction * q * self.counts_per_rad

    def clamp_raw(self, raw):
        if self.turn_mode == "single":
            lo, hi = self.info["limits"]
            return min(max(raw, lo), hi)
        return raw

    def cmd_range(self):
        """Range the joint may be commanded in: URDF limits, narrowed by single-turn motor limits."""
        lo, hi = self.lower, self.upper
        if self.turn_mode == "single":
            a, b = self.info["limits"]
            qa = self.cal.direction * (a - self.cal.zero_raw) / self.counts_per_rad
            qb = self.cal.direction * (b - self.cal.zero_raw) / self.counts_per_rad
            lo, hi = max(lo, min(qa, qb)), min(hi, max(qa, qb))
        return lo, hi

    def wrap_warning(self):
        if self.turn_mode != "single" or not self.cal.calibrated:
            return None
        lo, hi = self.cmd_range()
        if lo > self.lower + 0.035 or hi < self.upper - 0.035:
            return (f"single-turn mode limits {self.name} to [{_deg(lo):+.1f}°, {_deg(hi):+.1f}°] instead of "
                    f"[{_deg(self.lower):+.1f}°, {_deg(self.upper):+.1f}°] because its range crosses the motor's "
                    f"0/360° point (zero at {self.cal.zero_deg:.2f}°). Switch the motor to extended position "
                    f"(multi-turn) mode: Motors tab -> Setup.")
        return None


# ----------------------------------------------------------------------------- motions
class Trajectory:
    """Minimum-jerk move from start to goal, optionally through joint-space waypoints (via), e.g. the computed
    lowering path of a lie-down. then_release: switch torque off once it has arrived and settled."""
    max_speed = None

    def __init__(self, start, goal, duration, t0, name, via=(), then_release=False):
        self.start, self.goal, self.duration, self.t0, self.name = start, goal, duration, t0, name
        self.then_release = then_release
        self.settle = 0.3 if then_release else 0.0
        names = list(start)
        self.points = [dict(start)] + [{n: p[n] for n in names} for p in via] + [{n: goal[n] for n in names}]
        self.cum = [0.0]
        for a, b in zip(self.points, self.points[1:]):
            self.cum.append(self.cum[-1] + math.sqrt(sum((b[n] - a[n]) ** 2 for n in names)))

    def sample(self, now):
        s = min(1.0, max(0.0, (now - self.t0) / self.duration))
        w = s * s * s * (10.0 - 15.0 * s + 6.0 * s * s)          # minimum-jerk profile along the path
        d = w * self.cum[-1]
        k = max(0, min(len(self.points) - 2, bisect.bisect_right(self.cum, d) - 1))
        seg = self.cum[k + 1] - self.cum[k]
        f = (d - self.cum[k]) / seg if seg > 0 else 1.0
        a, b = self.points[k], self.points[k + 1]
        return {n: v + (b[n] - v) * f for n, v in a.items()}, now - self.t0 >= self.duration + self.settle

    def describe(self):
        return {"kind": "move", "name": self.name, "release": self.then_release}


class GaitMotion:
    max_speed = 7.0

    def __init__(self, gait, t0, vx, vy, wz):
        self.gait, self.t0 = gait, t0
        self.cmd = [vx, vy, wz]
        self.vel = [0.0, 0.0, 0.0]
        self.t_last = t0
        self.stop_at = None
        self.amp = 0.0
        self.err = 0.0
        self.name = "trot"

    def set_velocity(self, vx, vy, wz):
        self.cmd = [vx, vy, wz]

    def stop(self, now):
        if self.stop_at is None:
            self.stop_at = now
            self.amp_at_stop = self.amp

    def sample(self, now):
        dt = min(0.1, max(0.0, now - self.t_last))
        self.t_last = now
        k = min(1.0, dt / 0.4)
        self.vel = [v + (c - v) * k for v, c in zip(self.vel, self.cmd)]
        period = self.gait.period
        if self.stop_at is None:
            self.amp = min(1.0, (now - self.t0) / period)
        else:
            self.amp = max(0.0, self.amp_at_stop - (now - self.stop_at) / period)
        q, self.err = self.gait.q_at(now - self.t0, *self.vel, amp=self.amp)
        return q, self.stop_at is not None and self.amp <= 0.0

    def describe(self):
        return {"kind": "gait", "name": self.name, "vx": self.vel[0], "vy": self.vel[1], "wz": self.vel[2],
                "amp": round(self.amp, 2), "stopping": self.stop_at is not None, "ik_error_mm": round(self.err * 1000, 1)}


# ----------------------------------------------------------------------------- robot
class Robot:
    def __init__(self, cfg: RobotConfig | None = None, loop_hz=50.0, echo_log=False):
        self.cfg = cfg or RobotConfig.load()
        self.kin = QuadrupedKinematics(self.cfg.urdf)
        self.joints = {n: Joint(n, self.cfg.urdf.joints[n], self.cfg.cal[n]) for n in JOINT_ORDER}
        self.loop_hz = loop_hz
        self.echo_log = echo_log
        self.bus: DxlBus | None = None
        self.sim = None
        self.conn = {"connected": False}
        self._io = threading.RLock()
        self._state = threading.Lock()
        self._thread = None
        self._running = False
        self.q_cmd: dict[str, float] = {}
        self.q_target: dict[str, float] = {}
        self.motion = None
        self.settings = dict(DEFAULT_SETTINGS)
        self._since = {}                # (joint, condition) -> when it started, for conditions that must last
        self._critical_seen = set()     # faults already handled (each is handled once, when it appears)
        self.report = None              # peak load / lowest supply of the running motion
        self.last_report = None
        self.log = collections.deque(maxlen=400)
        self._seq = 0
        self.alerts = []
        self.calib_dirty = False
        self.dir_test = None
        self.last_scan = None
        self.busy = None
        self.hz = 0.0
        self.cycle = 0
        self._led_off = {}
        self._last_rediscover = 0.0
        self._t_motion = time.monotonic()
        self._p1_current_rr = 0
        for w in self.cfg.warnings:
            self.log_event("warn", w)

    # ------------------------------------------------------------------ logging
    def log_event(self, level, msg):
        with self._state:
            self._seq += 1
            self.log.append({"seq": self._seq, "t": time.time(), "level": level, "msg": msg})
        if self.echo_log:
            print(f"[{level}] {msg}", flush=True)

    def _names(self, names):
        if not names:
            return list(JOINT_ORDER)
        if isinstance(names, str):
            names = [names]
        out = []
        for n in names:
            if n in self.joints:
                out.append(n)
            elif n.upper() in ("FL", "FR", "BL", "BR"):
                out += [f"{n.upper()}_{p}_joint" for p in ("hip", "thigh", "calf")]
            elif f"{n}_joint" in self.joints:
                out.append(f"{n}_joint")
            else:
                raise RobotError(f"unknown joint {n!r}")
        return out

    def _require_bus(self):
        if self.bus is None:
            raise RobotError("not connected")
        return self.bus

    def joint_by_id(self, dxl_id):
        return next((j for j in self.joints.values() if j.id == dxl_id), None)

    # ------------------------------------------------------------------ connection
    def connect(self, port=None, baud=None, protocol=None, sim=False, sim_options=None, echo=None,
                require_motor=True):
        """Open the USB-RS485 port. protocol/baud None = auto-detect, echo None = auto-detect.
        When auto-detect finds no motor: require_motor raises; otherwise the port stays open (Protocol 2.0,
        57600 bps unless given) so that a scan can look for motors with other settings."""
        self.disconnect()
        with self._io:
            if sim:
                from .sim import SimPortHandler, build_sim_world
                opts = dict(sim_options or {})
                world = build_sim_world(self.cfg, protocol=int(opts.get("protocol", protocol or 2)),
                                        baud=int(opts.get("baud", baud or 1_000_000)),
                                        mode=opts.get("mode", "single"), echo=bool(opts.get("echo", False)),
                                        kin=self.kin, gravity=bool(opts.get("gravity", True)))
                bus = DxlBus("SIM", baud or 57600, protocol or 2, port_handler=SimPortHandler(world))
                port = "SIM"
            else:
                world = None
                port = port or auto_port()
                bus = DxlBus(port, baud or 57600, protocol or 2)
            bus.open()
            try:
                if echo is None:
                    bus.echo = bus.detect_echo()
                    if bus.echo:
                        self.log_event("warn", "The adapter echoes its own transmission (RX not disabled while "
                                               "sending). Echo cancelling is ON.")
                else:
                    bus.echo = bool(echo)
                if protocol is None or baud is None:
                    try:
                        protocol, baud = self._autodetect(bus, protocol, baud)
                    except RobotError as e:
                        if require_motor:
                            raise
                        protocol, baud = int(protocol or 2), int(baud or 57600)
                        bus.set_protocol(protocol)
                        bus.set_baudrate(baud)
                        self.log_event("warn", f"{e} The port stays open (Protocol {protocol}.0, {baud} bps): "
                                               f"use Scan to find motors with other IDs or settings.")
                else:
                    bus.set_protocol(int(protocol))
                    bus.set_baudrate(int(baud))
            except Exception:
                bus.close()
                raise
            self.bus, self.sim = bus, world
            latency = ftdi_latency_ms(port) if not sim else None
            self.conn = {"connected": True, "port": port, "baud": bus.baudrate, "protocol": bus.protocol,
                         "sim": bool(sim), "echo": bus.echo, "latency_ms": latency}
            self.log_event("info", f"Connected {port} at {bus.baudrate} bps, Protocol {bus.protocol}.0"
                                   f"{' (simulated motors)' if sim else ''}")
            if latency and latency > 2:
                self.log_event("warn", f"FTDI latency timer of {port} is {latency} ms. Set it to 1 ms for a fast "
                                       f"control loop (Device Manager > Ports > {port} > Port Settings > Advanced).")
            self._discover_all()
            self.conn["motors_found"] = sum(j.online for j in self.joints.values())
            self._running = True
            self._thread = threading.Thread(target=self._loop, name="rumi-control", daemon=True)
            self._thread.start()
        return self.conn

    def _autodetect(self, bus, protocol=None, baud=None):
        ids = sorted({j.id for j in self.joints.values()} | {1})
        for proto in ([int(protocol)] if protocol else [2, 1]):
            T = TABLES[proto]
            preferred = [57600, 1_000_000, 115200, 2_000_000, 3_000_000, 4_000_000, 500000, 9600, 19200, 2_500_000]
            bauds = [int(baud)] if baud else [b for b in preferred if b in T.BAUD_CODES]
            for b in bauds:
                self.busy = f"auto-detect: Protocol {proto}.0 at {b} bps"
                bus.set_protocol(proto)
                bus.set_baudrate(b)
                for dxl_id in ids:
                    if bus.ping(dxl_id) is not None:
                        self.busy = None
                        self.log_event("info", f"Auto-detect: ID {dxl_id} answered with Protocol {proto}.0 at {b} bps")
                        return proto, b
        self.busy = None
        raise RobotError("No motor answered (tried Protocol 2.0 and 1.0 at the usual baud rates). Check the "
                         "12 V supply, the RS-485 wiring (D+/D-), and that the right port is selected.")

    def disconnect(self):
        self._running = False
        if self._thread is not None:
            self._thread.join(timeout=2.0)
            self._thread = None
        with self._io:
            if self.bus is not None:
                self.bus.close()
                self.log_event("info", "Disconnected")
            self.bus = None
            self.sim = None
            self.conn = {"connected": False}
            self.q_cmd.clear()
            self.q_target.clear()
            self.motion = None
            self.report = None
            self.dir_test = None
            self._since.clear()
            self._critical_seen.clear()
            for j in self.joints.values():
                j.reset_live()

    def _discover(self, j):
        bus, T = self.bus, self.bus.T
        model = bus.ping(j.id)
        if model is None:
            j.online = False
            return False
        try:
            data, _ = bus.read_block(j.id, *T.EEPROM)
            info = T.decode_eeprom(data)
            if bus.protocol == 2:
                slow, _ = bus.read_block(j.id, *T.SLOW)
                s = T.decode_slow(slow)
                j.torque, j.error, j.led = s["torque"], s["hw_error"], s["led"]
                info["status_return"] = s["status_return"]
            raw = bus.read(j.id, T.PRESENT_POSITION, signed=True)
        except DxlError as e:
            self.log_event("warn", f"{j.name} (ID {j.id}) answered ping but reading failed: {e}")
            j.online = False
            return False
        was_online = j.online
        j.info, j.model, j.firmware = info, info["model"], info["firmware"]
        j.raw, j.q = raw, j.q_of(raw)
        j.online, j.misses, j.updated = True, 0, time.monotonic()
        if not was_online and model not in MX64_MODELS:
            self.log_event("warn", f"ID {j.id} is a {model_name(model)}, not an MX-64; units may differ")
        if info.get("status_return", 2) < 2:
            self.log_event("warn", f"ID {j.id}: Status Return Level is {info['status_return']}, writes cannot be "
                                   f"confirmed; set it to 2")
        w = j.wrap_warning()
        if w and not was_online:
            self.log_event("warn", w)
        return True

    def _discover_all(self):
        found = [j.name for j in self.joints.values() if self._discover(j)]
        missing = [f"{j.name} (ID {j.id})" for j in self.joints.values() if not j.online]
        self.log_event("info" if not missing else "warn",
                       f"{len(found)}/12 motors answer" + (f"; missing: {', '.join(missing)}" if missing else ""))

    # ------------------------------------------------------------------ control loop
    def _loop(self):
        period = 1.0 / self.loop_hz
        window_start, window_cycles = time.perf_counter(), 0
        while self._running:
            t0 = time.perf_counter()
            try:
                with self._io:
                    if self.bus is not None and self._running:
                        self._cycle()
            except Exception as e:  # keep the loop alive, report the problem
                self.log_event("error", f"control loop: {type(e).__name__}: {e}")
                time.sleep(0.2)
            window_cycles += 1
            elapsed = time.perf_counter() - window_start
            if elapsed >= 0.5:
                self.hz = window_cycles / elapsed
                window_start, window_cycles = time.perf_counter(), 0
            time.sleep(max(0.0, period - (time.perf_counter() - t0)))

    def _cycle(self):
        bus, T = self.bus, self.bus.T
        now = time.monotonic()
        online = [j for j in self.joints.values() if j.online]
        res = bus.group_read([j.id for j in online], T.FAST)
        alert = False
        for j in online:
            data, err = res[j.id]
            if data is None:
                j.misses += 1
                if j.misses >= 5:
                    self._lost(j)
                continue
            j.misses, j.updated = 0, now
            d = T.decode_fast(data)
            j.raw, j.goal_raw, j.moving = d["raw"], d["goal"], bool(d["moving"])
            j.q = j.q_of(j.raw)
            j.dq = j.cal.direction * d["rpm"] * TWO_PI / 60.0 / j.cal.gear_ratio
            j.voltage, j.temperature = d["voltage"], d["temperature"]
            if bus.protocol == 2:
                j.current_a = d["current_a"]
                j.effort = min(100.0, abs(d["pwm"]) * 100.0 / (j.info.get("pwm_limit") or 885))
                j.alert = bool(err & 0x80)
                alert |= j.alert
            else:
                j.load_pct, j.led, j.torque_limit = d["load_pct"], d["led"], d["torque_limit"]
                j.torque = d["torque"] and d["torque_limit"] > 0     # an alarm shutdown zeroes Torque Limit
                j.effort = min(100.0, abs(d["load_pct"]))
                j.error = err & ~TABLES[1].FAILURE_BITS
        if bus.protocol == 2 and online and (alert or self.cycle % 5 == 0):
            res = bus.group_read([j.id for j in online], T.SLOW)
            for j in online:
                data, _ = res[j.id]
                if data is not None:
                    s = T.decode_slow(data)
                    j.torque, j.error, j.led = s["torque"], s["hw_error"], s["led"]
        if bus.protocol == 1 and online and self.cycle % 4 == 0:
            j = online[self._p1_current_rr % len(online)]
            self._p1_current_rr += 1
            try:
                j.current_a = (bus.read(j.id, T.CURRENT) - 2048) * 0.0045
            except DxlError:
                pass
        for j in online:
            if j.torque and j.name not in self.q_cmd and j.cal.calibrated and j.q is not None:
                lo, hi = j.cmd_range()
                self.q_cmd[j.name] = j.q
                self.q_target[j.name] = min(max(j.q, lo), hi)
                self.log_event("info", f"{j.name}: torque was already on, holding its position")
        lost = []
        for n in list(self.q_cmd):
            j = self.joints[n]
            if j.online and not j.torque:
                self.q_cmd.pop(n, None)
                self.q_target.pop(n, None)
                why = ", ".join(T.error_names(j.error)) or (
                    "alarm shutdown (Torque Limit 0)" if j.torque_limit == 0 else "torque switched off outside this program")
                lost.append(f"{n} (ID {j.id}) lost torque: {why}")
                key = self._error_key(j)
                if key:
                    self._critical_seen.add(key)        # the same event: _safety need not report it again
        if lost:
            self._fault(lost)
        if now - self._last_rediscover > 1.0:
            self._last_rediscover = now
            missing = [j for j in self.joints.values() if not j.online]
            if missing:
                j = missing[self.cycle % len(missing)]
                if self._discover(j):
                    self.log_event("info", f"{j.name} (ID {j.id}) is back online")
        self._dir_test_update(now)
        self._safety(now)
        self._motion_step(now)
        for dxl_id, t_off in list(self._led_off.items()):
            if now >= t_off:
                self._led_off.pop(dxl_id, None)
                try:
                    bus.write(dxl_id, T.LED, 0, check=False)
                except DxlError:
                    pass
        self.cycle += 1

    def _lost(self, j):
        j.online = False
        j.torque = False
        if j.name in self.q_cmd:
            self.q_cmd.pop(j.name, None)
            self.q_target.pop(j.name, None)
            self._fault([f"{j.name} (ID {j.id}) stopped answering while powered"])
        else:
            self.log_event("warn", f"{j.name} (ID {j.id}) stopped answering")

    def _held(self, key, cond, now):
        """How long `cond` has been true without a break (0 when false)."""
        if not cond:
            self._since.pop(key, None)
            return 0.0
        return now - self._since.setdefault(key, now)

    def _latched(self, j):
        """Motor errors that stay until cleared (the input voltage flag comes and goes with the supply)."""
        return [n for n in self.bus.T.error_names(j.error) if n != "input voltage"]

    def _error_key(self, j):
        latched = self._latched(j)
        return f"{j.name}:error:{','.join(latched)}" if latched else None

    def _safety(self, now):
        s = self.settings
        T = self.bus.T
        alerts = []
        critical = []                    # (key, reason): each key is handled once, when it appears
        low_supply, weak_supply = [], []
        for j in self.joints.values():
            tag = f"{j.name} (ID {j.id})"
            if not j.online:
                alerts.append(("warn", f"{tag} not answering"))
                continue
            names = T.error_names(j.error)
            latched = self._latched(j)
            if latched:
                fix = "Clear errors reboots it" if self.bus.protocol == 2 else "Clear errors gives its torque back"
                alerts.append(("error", f"{tag}: {', '.join(latched)} error; {fix}"))
                critical.append((self._error_key(j), f"{j.name} {', '.join(latched)} error"))
            elif self.bus.protocol == 1 and j.torque_limit == 0:
                alerts.append(("error", f"{tag}: Torque Limit is 0 after an alarm; Clear errors gives it back"))
            if "input voltage" in names:
                alerts.append(("warn", f"{tag}: supply voltage outside the motor's limits (sagging under load?)"))
            if j.temperature is not None:
                if j.temperature >= s["temp_stop"]:
                    alerts.append(("error", f"{tag} at {j.temperature}°C"))
                    critical.append((f"{j.name}:temp", f"{j.name} at {j.temperature}°C"))
                elif j.temperature >= s["temp_warn"]:
                    alerts.append(("warn", f"{tag} at {j.temperature}°C"))
            if j.voltage is not None and j.voltage > 1.0:
                if self._held((j.name, "volt"), j.voltage < s["volt_stop"], now) >= 0.3:
                    low_supply.append(j)
                elif j.voltage < s["volt_warn"]:
                    weak_supply.append(j)
            w = j.wrap_warning()
            if w:
                alerts.append(("warn", w))
            powered = j.name in self.q_cmd
            effort = j.effort if powered else None
            high = self._held((j.name, "effort"), effort is not None and effort >= s["effort_stop"], now)
            warn = self._held((j.name, "effort_warn"), effort is not None and effort >= s["effort_warn"], now)
            if high >= s["effort_time"]:
                alerts.append(("error", f"{tag} at {effort:.0f}% of its maximum output for {high:.1f} s"))
                critical.append((f"{j.name}:effort", f"{j.name} at {effort:.0f}% of its maximum output for {high:.1f} s "
                                                     f"(overload protection)"))
            elif warn >= 0.3:
                alerts.append(("warn", f"{tag} at {effort:.0f}% of its maximum output"))
            if powered and j.q is not None and abs(j.q - self.q_cmd[j.name]) > 0.35:
                alerts.append(("warn", f"{j.name} is {_deg(abs(j.q - self.q_cmd[j.name])):.0f}° away from its "
                                       f"command (blocked or overloaded?)"))
        for group, level in ((low_supply, "error"), (weak_supply, "warn")):   # one alert for the shared supply
            if group:
                worst = min(group, key=lambda j: j.voltage)
                more = f" and {len(group) - 1} more" if len(group) > 1 else ""
                text = f"supply {worst.voltage:.1f} V at {worst.name} (ID {worst.id}){more}"
                if level == "error":
                    alerts.append(("error", f"Low {text}: battery empty or supply too weak?"))
                    critical.append(("supply", text))
                else:
                    alerts.append(("warn", f"Low {text}"))
        new = [why for key, why in critical if key not in self._critical_seen]
        self._critical_seen = {key for key, _ in critical}
        if new:
            self._fault(new)
        with self._state:
            self.alerts = alerts

    # ------------------------------------------------------------------ faults
    def _fault(self, reasons):
        """Reaction to a new fault (called once per fault from the control loop): settings['fault_action']."""
        why = "; ".join(reasons)
        if not self.q_cmd:
            self.log_event("error", f"{why} (no joint has torque)")
            return
        during = self._finish_report(interrupted=True)
        action = self.settings["fault_action"]
        motion = self.motion
        if action == "release":
            self._release(f"{why}. Torque off on all joints (fault action: release){during}")
        elif action == "lie_down" and "rest" in self.kin.poses:
            if isinstance(motion, Trajectory) and motion.then_release:
                self.log_event("error", f"{why}. Already lying down{during}")
            else:
                self._start_lie_down(f"{why}. Lying down, then torque off{during}", "error")
        else:
            self.motion = None
            self.log_event("error", f"{why}. Motion stopped, holding position{during}")

    def _release(self, msg, level="error"):
        """Torque off on every motor from inside the control loop: broadcast (needs no reply), then each
        powered motor once more on its own, so one corrupted packet cannot leave a motor holding."""
        bus = self.bus
        for _ in range(2):
            bus.write_no_reply(BROADCAST_ID, bus.T.TORQUE_ENABLE, 0)
        for n in self.q_cmd:
            j = self.joints[n]
            j.torque = False
            try:
                bus.write(j.id, bus.T.TORQUE_ENABLE, 0, check=False)
            except DxlError:
                pass
        self.q_cmd.clear()
        self.q_target.clear()
        self.motion = None
        self.log_event(level, msg)

    def _start_lie_down(self, msg, level="info"):
        """Lower the body to the 'rest' pose along the computed path (feet stay where they are), then release."""
        active = list(self.q_cmd)
        start = {n: self.q_cmd[n] for n in active}
        path = self.kin.rest_path                                  # stand ... rest, 1 cm apart
        dist = [max(abs(p[n] - start[n]) for n in active) for p in path]
        k = min(range(len(path)), key=dist.__getitem__)            # join the path where it is closest
        duration = min(5.0, max(1.5, dist[k] / 0.6 + 0.15 * (len(path) - 1 - k)))
        self.motion = Trajectory(start, path[-1], duration, time.monotonic(), "lie down", via=path[k:-1],
                                 then_release=True)
        self.log_event(level, msg)

    def _track(self, now):
        """Peak output, peak current and lowest supply voltage while a motion runs."""
        m, rep = self.motion, self.report
        if rep is not None and rep["motion"] is not m:
            self._finish_report(interrupted=True)
            rep = None
        if m is None:
            return
        if rep is None:
            rep = self.report = {"motion": m, "name": m.name, "t0": now, "effort": {}, "current": {}, "vmin": None}
        for n in self.q_cmd:
            j = self.joints[n]
            if j.effort is not None:
                rep["effort"][n] = max(rep["effort"].get(n, 0.0), j.effort)
            if j.current_a is not None:
                rep["current"][n] = max(rep["current"].get(n, 0.0), abs(j.current_a))
        volts = [j.voltage for j in self.joints.values() if j.online and j.voltage is not None and j.voltage > 1.0]
        if volts:
            rep["vmin"] = min(volts) if rep["vmin"] is None else min(rep["vmin"], min(volts))

    def _finish_report(self, interrupted=False):
        """Close the report of the current motion. Returns ' · peak …' for the log ('' if there was none)."""
        rep, self.report = self.report, None
        if rep is None:
            return ""
        key, floor = (rep["effort"], 5.0) if rep["effort"] else (rep["current"], 0.3)
        top = [n for n in sorted(key, key=lambda n: -key[n])[:3] if key[n] >= floor]     # loaded joints only
        peaks = [{"joint": n, "effort": rep["effort"].get(n), "current_a": rep["current"].get(n)} for n in top]
        parts = []
        for p in peaks:
            vals = [f"{p['effort']:.0f}%" if p["effort"] is not None else None,
                    f"{p['current_a']:.2f} A" if p["current_a"] is not None else None]
            parts.append(f"{p['joint'].replace('_joint', '')} {' '.join(v for v in vals if v)}")
        text = ("peak load " + ", ".join(parts)) if parts else ""
        if rep["vmin"] is not None:
            text += f"{'; ' if text else ''}lowest supply {rep['vmin']:.1f} V"
        self.last_report = {"name": rep["name"], "interrupted": interrupted, "t": time.time(),
                            "seconds": round(time.monotonic() - rep["t0"], 2), "peaks": peaks, "vmin": rep["vmin"],
                            "text": text}
        if not text:
            return ""
        return f". During {rep['name']}: {text}" if interrupted else f" · {text}"

    def _motion_step(self, now):
        dt = min(0.1, max(0.0, now - self._t_motion))
        self._t_motion = now
        if not self.q_cmd:
            self.motion = None
            self._track(now)
            return
        self._track(now)
        motion = self.motion
        vmax = self.settings["max_speed"]
        if motion is not None:
            target, done = motion.sample(now)
            for n, v in target.items():
                if n in self.q_cmd:
                    self.q_target[n] = v
            vmax = max(vmax, motion.max_speed or 0.0)
            if done:
                self.motion = None
                rep = self._finish_report()
                if getattr(motion, "then_release", False):
                    self._release(f"{motion.name} finished: torque off{rep}", "info")
                    return
                self.log_event("info", f"{motion.name} finished{rep}")
        step_max = vmax * dt
        goals = {}
        for n, qc in self.q_cmd.items():
            j = self.joints[n]
            if not j.online or j.raw is None:
                continue
            lo, hi = j.cmd_range()
            qt = min(max(self.q_target.get(n, qc), lo), hi)
            qc += max(-step_max, min(step_max, qt - qc))
            self.q_cmd[n] = qc
            goals[j.id] = int(round(j.clamp_raw(j.raw_of(qc, j.raw))))
        self.bus.sync_write(self.bus.T.GOAL_POSITION, goals)

    # ------------------------------------------------------------------ torque
    def _torque_problems(self, j):
        tag = f"{j.name} (ID {j.id})"
        if not j.online:
            return [f"{tag} is not answering"]
        out = []
        if not j.cal.calibrated:
            out.append(f"{tag} is not calibrated (Calibrate tab)")
        if j.turn_mode not in ("single", "multi"):
            out.append(f"{tag} is in {j.info.get('operating_mode_name')} mode; position control needs position or "
                       f"extended position mode (Motors tab -> Setup)")
        names = self.bus.T.error_names(j.error)
        if names:
            out.append(f"{tag} has a hardware error ({', '.join(names)}): find the cause, then Clear errors "
                       f"(or power-cycle it)")
        if j.temperature is not None and j.temperature >= self.settings["temp_stop"]:
            out.append(f"{tag} is at {j.temperature}°C (limit {self.settings['temp_stop']:.0f}°C): let it cool down")
        if j.voltage is not None and 1.0 < j.voltage < self.settings["volt_stop"]:
            out.append(f"{tag} gets {j.voltage:.1f} V (minimum {self.settings['volt_stop']:.1f} V): charge the "
                       f"battery or check the supply")
        if j.q is None:
            out.append(f"{tag}: no position reading yet")
        elif j.cal.calibrated:
            tol = math.radians(self.settings["limit_tolerance_deg"])
            lo, hi = j.cmd_range()
            if j.q < j.lower - tol or j.q > j.upper + tol:
                out.append(f"{tag} reads {_deg(j.q):+.1f}° but its URDF range is [{_deg(j.lower):+.1f}°, "
                           f"{_deg(j.upper):+.1f}°]: check its calibration (zero, direction)")
            elif (lo > j.lower and j.q < lo - 0.005) or (hi < j.upper and j.q > hi + 0.005):
                # single-turn mode and the joint sits beyond the motor's 0/360° point: the motor could only
                # hold it there, never bring it back across, so refuse instead of leaving it stuck
                out.append(f"{tag} reads {_deg(j.q):+.1f}°, past the motor's 0/360° point (single-turn mode allows "
                           f"[{_deg(lo):+.1f}°, {_deg(hi):+.1f}°]): move it back by hand or switch the motor to "
                           f"extended position mode (Motors tab -> Setup)")
        return out

    def torque_on(self, names=None):
        names = self._names(names)
        with self._io:
            bus = self._require_bus()
            T = bus.T
            problems = [p for n in names if n not in self.q_cmd for p in self._torque_problems(self.joints[n])]
            if problems:
                raise RobotError("Torque not enabled:\n- " + "\n- ".join(problems))
            for n in names:
                j = self.joints[n]
                if n in self.q_cmd:
                    continue
                raw = bus.read(j.id, T.PRESENT_POSITION, signed=True)
                j.raw, j.q = raw, j.q_of(raw)
                rpm = self.settings["profile_speed"] * 60.0 / TWO_PI * j.cal.gear_ratio
                if bus.protocol == 2:
                    limit = int(j.info.get("velocity_limit_rpm", 1e9) / T.VELOCITY_RPM) or 1
                    bus.write(j.id, T.PROFILE_VELOCITY, max(1, min(limit, round(rpm / T.VELOCITY_RPM))))
                else:
                    bus.write(j.id, T.MOVING_SPEED, max(1, min(1023, round(rpm / T.SPEED_RPM))))
                bus.write(j.id, T.GOAL_POSITION, raw)
                if bus.protocol == 1:          # an earlier alarm shutdown may have left Torque Limit at 0
                    bus.write(j.id, T.TORQUE_LIMIT, int(j.info.get("max_torque") or 1023))
                    j.torque_limit = int(j.info.get("max_torque") or 1023)
                bus.write(j.id, T.TORQUE_ENABLE, 1)
                j.torque = True
                lo, hi = j.cmd_range()
                self.q_cmd[n] = j.q
                self.q_target[n] = min(max(j.q, lo), hi)
            self._t_motion = time.monotonic()
        self.log_event("info", f"Torque ON: {_short(names)}")

    def torque_off(self, names=None):
        names = self._names(names)
        failed = []
        with self._io:
            bus = self._require_bus()
            for n in names:
                j = self.joints[n]
                self.q_cmd.pop(n, None)
                self.q_target.pop(n, None)
                if not j.online:
                    continue
                try:
                    bus.write(j.id, bus.T.TORQUE_ENABLE, 0, check=False)
                    j.torque = False
                except DxlError as e:
                    failed.append(str(e))
            if not self.q_cmd:
                self.motion = None
        self.log_event("info", f"Torque OFF: {_short(names)}")
        if failed:
            raise RobotError("Torque off failed:\n" + "\n".join(failed))

    def estop(self):
        """Emergency stop: broadcast Torque Enable = 0 to every motor on the bus."""
        self.motion = None
        if not self._io.acquire(timeout=0.25):
            # A long operation (connect, scan...) holds the bus: send between its packets now, and again
            # below once it is free, so that no goal write of a running cycle can come after the stop.
            bus = self.bus
            if bus is not None:
                for _ in range(3):
                    bus.write_no_reply(BROADCAST_ID, bus.T.TORQUE_ENABLE, 0)
            self._io.acquire()
        try:
            if self.bus is not None:
                for _ in range(3):
                    self.bus.write_no_reply(BROADCAST_ID, self.bus.T.TORQUE_ENABLE, 0)
            for j in self.joints.values():
                j.torque = False
            self.q_cmd.clear()
            self.q_target.clear()
        finally:
            self._io.release()
        self.log_event("error", "EMERGENCY STOP: torque off on all motors")

    # ------------------------------------------------------------------ motions
    def _require_not_lying_down(self):
        m = self.motion
        if isinstance(m, Trajectory) and m.then_release:
            raise RobotError("lying down (then torque off): wait until it has finished, or press E-STOP")

    def go_to(self, q_goal, duration=2.0, name="move"):
        with self._io:
            self._require_bus()
            self._require_not_lying_down()
            active = [n for n in q_goal if n in self.q_cmd]
            if not active:
                raise RobotError("Torque is off: turn torque on first")
            goal = {}
            for n in active:
                lo, hi = self.joints[n].cmd_range()
                goal[n] = min(max(q_goal[n], lo), hi)
            start = {n: self.q_cmd[n] for n in active}
            self.motion = Trajectory(start, goal, max(0.2, float(duration)), time.monotonic(), name)
        idle = [n for n in q_goal if n not in self.q_cmd]
        if idle:
            self.log_event("warn", f"{name}: not moving joints without torque: {_short(idle)}")
        self.log_event("info", f"{name} ({float(duration):.1f} s)")

    def go_to_pose(self, name, duration=2.0):
        if name not in self.kin.poses:
            raise RobotError(f"unknown pose {name!r}; known: {', '.join(self.kin.poses)}")
        self.go_to(self.kin.poses[name], duration, f"pose '{name}'")

    def set_targets(self, targets):
        """Direct joint targets (rad), e.g. from sliders. Rate-limited by settings['max_speed']."""
        with self._io:
            if isinstance(self.motion, GaitMotion):
                raise RobotError("stop the gait first")
            self._require_not_lying_down()
            self.motion = None
            for n, v in targets.items():
                if n not in self.joints:
                    raise RobotError(f"unknown joint {n!r}")
                if n in self.q_cmd:
                    self.q_target[n] = float(v)

    def body_pose(self, height=None, x=0.0, y=0.0, roll=0.0, pitch=0.0, yaw=0.0, duration=0.8):
        z = 0.0 if height is None else float(height) - self.kin.stand_height
        seed = dict(self.q_cmd) if len(self.q_cmd) == 12 else None
        q, err = self.kin.body_pose(x, y, z, roll, pitch, yaw, seed=seed)
        if err > 0.004:
            raise RobotError(f"body pose out of reach (feet {err * 1000:.0f} mm off); reduce the values")
        self.go_to(q, duration, "body pose")
        return q

    def gait_start(self, vx=0.0, vy=0.0, wz=0.0, period=0.5, step_height=0.04):
        with self._io:
            self._require_bus()
            self._require_not_lying_down()
            if len(self.q_cmd) < 12:
                raise RobotError("turn torque on for all 12 joints first")
            dev = max(abs(self.q_cmd[n] - self.kin.stand_q[n]) for n in JOINT_ORDER)
            if dev > 0.12:
                raise RobotError("go to the 'stand' pose first")
            if self.hz and self.hz < 25:
                self.log_event("warn", f"control loop runs at {self.hz:.0f} Hz; the gait needs ~50 Hz "
                                       f"(1 Mbps baud, return delay 0, FTDI latency 1 ms)")
            gait = TrotGait(self.kin, period=float(period), step_height=float(step_height))
            self.motion = GaitMotion(gait, time.monotonic(), float(vx), float(vy), float(wz))
        self.log_event("info", f"Trot started (period {period} s, step {step_height * 100:.1f} cm)")

    def gait_set(self, vx=0.0, vy=0.0, wz=0.0):
        m = self.motion
        if isinstance(m, GaitMotion):
            m.set_velocity(float(vx), float(vy), float(wz))

    def gait_stop(self):
        m = self.motion
        if isinstance(m, GaitMotion):
            m.stop(time.monotonic())
            self.log_event("info", "Trot stopping (returns to stand)")

    def lie_down(self):
        """Lower the body to the 'rest' pose with the feet kept where they stand, then switch torque off."""
        with self._io:
            self._require_bus()
            if not self.q_cmd:
                raise RobotError("Torque is off: the robot is not holding itself up")
            if "rest" not in self.kin.poses:
                raise RobotError("no rest pose could be computed for this URDF")
            if isinstance(self.motion, GaitMotion):
                raise RobotError("stop the trot first")
            self._require_not_lying_down()
            self._finish_report(interrupted=True)
            self._start_lie_down(f"Lying down ({self.kin.rest_drop * 100:.0f} cm lower), then torque off")

    def clear_errors(self):
        """Clear latched motor alarms (overload, overheating, ...): reboot on Protocol 2.0, give the torque back
        on Protocol 1.0 (Torque Limit = Max Torque, with Torque Enable off so nothing moves). Only motors
        without torque are touched. Returns the joints that were cleared."""
        with self._io:
            bus = self._require_bus()
            T = bus.T
            bad = [j for j in self.joints.values()
                   if j.online and (j.error or (bus.protocol == 1 and j.torque_limit == 0))]
            powered = [j.name for j in bad if j.name in self.q_cmd]
            if powered:
                raise RobotError(f"{_short(powered)} still hold torque; turn torque off first")
            for j in bad:
                if bus.protocol == 2:
                    bus.reboot(j.id)
                else:
                    bus.write(j.id, T.TORQUE_ENABLE, 0, check=False)
                    bus.write(j.id, T.TORQUE_LIMIT, int(j.info.get("max_torque") or 1023))
            if bad:
                time.sleep(0.3)
                for j in bad:
                    self._discover(j)
        if bad:
            self.log_event("info", f"Cleared errors ({'reboot' if bus.protocol == 2 else 'Torque Limit restored'}): "
                                   f"{_short(j.name for j in bad)}. If it happens again, look for the cause: "
                                   f"supply voltage, a blocked leg, calibration")
        return [j.name for j in bad]

    def update_settings(self, values):
        """Change settings (validated). Numbers come as numbers or strings; fault_action is one of FAULT_ACTIONS."""
        new = {}
        for k, v in values.items():
            if k not in self.settings:
                raise RobotError(f"unknown setting {k!r}")
            if k == "fault_action":
                if v not in FAULT_ACTIONS:
                    raise RobotError(f"fault_action must be one of: {', '.join(FAULT_ACTIONS)}")
                new[k] = v
                continue
            try:
                x = float(v)
            except (TypeError, ValueError):
                raise RobotError(f"{k} must be a number") from None
            lo, hi = SETTING_RANGES.get(k, (-math.inf, math.inf))
            if not lo <= x <= hi:
                raise RobotError(f"{k} must be between {lo:g} and {hi:g}")
            new[k] = x
        self.settings.update(new)
        if new:
            self.log_event("info", "Settings: " + ", ".join(f"{k} {v}" for k, v in new.items()))
        return dict(self.settings)

    # ------------------------------------------------------------------ calibration
    def _require_torque_off(self, names, what):
        on = [n for n in names if self.joints[n].torque or n in self.q_cmd]
        if on:
            raise RobotError(f"{what}: turn torque off first for {_short(on)}")

    def calib_capture(self, names=None, reference=None):
        """The listed joints are physically at `reference` angles (rad; default all 0 = zero pose):
        store the motor reading that corresponds to joint angle 0."""
        names = self._names(names)
        reference = reference or {}
        changes = []
        with self._io:
            bus = self._require_bus()
            self._require_torque_off(names, "capture")
            offline = [n for n in names if not self.joints[n].online]
            if offline:
                raise RobotError(f"not answering: {_short(offline)}")
            for n in names:
                j = self.joints[n]
                raw = bus.read(j.id, bus.T.PRESENT_POSITION, signed=True)
                zero_raw = raw - j.cal.direction * float(reference.get(n, 0.0)) * j.counts_per_rad
                old = j.cal.zero_deg
                j.cal.zero_deg = round((zero_raw % 4096) * 360.0 / 4096.0, 3)
                j.cal.calibrated = True
                j.raw, j.q = raw, j.q_of(raw)
                changes.append({"joint": n, "old": old, "new": j.cal.zero_deg})
            self.calib_dirty = True
        for c in changes:
            self.log_event("info", f"{c['joint']}: zero {c['old']:.2f}° -> {c['new']:.2f}°")
        return changes

    def calib_direction_test(self, name):
        name = self._names(name)[0]
        with self._io:
            self._require_bus()
            self._require_torque_off([name], "direction test")
            j = self.joints[name]
            if not j.online or j.raw is None:
                raise RobotError(f"{name} is not answering")
            hint = self.kin.describe_positive(name, {n: (self.joints[n].q or 0.0) for n in JOINT_ORDER})
            self.dir_test = {"joint": name, "raw0": j.raw, "t0": time.monotonic(), "result": None, "hint": hint}
        self.log_event("info", f"Direction test {name}: move it by hand in the + direction ({hint})")

    def calib_direction_cancel(self):
        self.dir_test = None

    def _dir_test_update(self, now):
        t = self.dir_test
        if not t or t["result"] is not None:
            return
        j = self.joints[t["joint"]]
        if j.raw is None:
            return
        delta = wrap_counts(j.raw - t["raw0"])
        if abs(delta) >= 6.0 * 4096 / 360.0:
            new = 1 if delta > 0 else -1
            changed = new != j.cal.direction
            j.cal.direction = new
            j.q = j.q_of(j.raw)
            t["result"] = new
            t["changed"] = changed
            if changed:
                self.calib_dirty = True
            self.log_event("info", f"{j.name}: direction {'+1' if new > 0 else '-1'}"
                                   f"{' (changed)' if changed else ' (unchanged)'}")
        elif now - t["t0"] > 60:
            t["result"] = "timeout"
            self.log_event("warn", f"Direction test {j.name}: no movement within 60 s")

    def calib_set(self, name, zero_deg=None, direction=None, calibrated=None):
        name = self._names(name)[0]
        with self._io:
            self._require_torque_off([name], "calibration change")
            c = self.joints[name].cal
            if zero_deg is not None:
                c.zero_deg = float(zero_deg) % 360.0
            if direction is not None:
                c.direction = -1 if int(direction) < 0 else 1
            if calibrated is not None:
                c.calibrated = bool(calibrated)
            j = self.joints[name]
            if j.raw is not None:
                j.q = j.q_of(j.raw)
            self.calib_dirty = True
        self.log_event("info", f"{name}: zero {c.zero_deg:.3f}°, direction {c.direction:+d}, "
                               f"{'calibrated' if c.calibrated else 'not calibrated'}")

    def calib_save(self):
        with self._io:
            backup = save_calibration(self.cfg.calib_path, self.cfg.cal)
            self.calib_dirty = False
        self.log_event("info", f"Calibration saved to {self.cfg.calib_path.name}"
                               f"{f' (previous file: calib_backups/{backup.name})' if backup else ''}")
        return str(backup) if backup else None

    def calib_reload(self):
        with self._io:
            self._require_torque_off(list(JOINT_ORDER), "reload calibration")
            self.cfg.reload_calibration()
            for n, j in self.joints.items():
                j.cal = self.cfg.cal[n]
                if j.raw is not None:
                    j.q = j.q_of(j.raw)
            self.calib_dirty = False
        self.log_event("info", f"Calibration reloaded from {self.cfg.calib_path.name}")

    # ------------------------------------------------------------------ motors / IDs
    def _require_no_torque(self, what):
        if self.q_cmd:
            raise RobotError(f"{what}: turn torque off first (motors would be left unattended)")

    def scan(self, protocols=(2, 1), bauds=None, max_id=30):
        """Search every protocol/baud combination for motors. Restores the connection afterwards."""
        with self._io:
            bus = self._require_bus()
            self._require_no_torque("scan")
            orig = (bus.protocol, bus.baudrate)
            expected = {j.id: j.name for j in self.joints.values()}
            results = []
            t0 = time.time()
            try:
                for proto in protocols:
                    T = TABLES[int(proto)]
                    for b in (bauds or [57600, 1_000_000, 115200, 2_000_000, 3_000_000, 4_000_000, 9600]):
                        if int(b) not in T.BAUD_CODES:
                            continue
                        self.busy = f"Scanning Protocol {proto}.0 at {b} bps"
                        bus.set_protocol(int(proto))
                        bus.set_baudrate(int(b))
                        for dxl_id, info in sorted(bus.scan(range(0, int(max_id) + 1)).items()):
                            results.append({"protocol": int(proto), "baud": int(b), "id": dxl_id,
                                            "model": info["model"], "model_name": model_name(info["model"]),
                                            "firmware": info["firmware"], "joint": expected.get(dxl_id)})
            finally:
                bus.set_protocol(orig[0])
                bus.set_baudrate(orig[1])
                self.busy = None
            self.last_scan = {"t": time.time(), "seconds": round(time.time() - t0, 1), "results": results,
                              "protocols": list(protocols), "max_id": int(max_id)}
            self._discover_all()
        self.log_event("info", f"Scan found {len(results)} motor(s) in {self.last_scan['seconds']} s")
        return results

    def set_id(self, old, new):
        old, new = int(old), int(new)
        with self._io:
            bus = self._require_bus()
            self._require_no_torque("change ID")
            if not 0 <= new <= 252:
                raise RobotError("IDs go from 0 to 252")
            if bus.ping(old) is None:
                raise RobotError(f"no motor answers at ID {old} (Protocol {bus.protocol}.0, {bus.baudrate} bps)")
            if old == new:
                return
            if bus.ping(new) is not None:
                raise RobotError(f"ID {new} is already used by another motor on the bus")
            bus.write(old, bus.T.TORQUE_ENABLE, 0, check=False)
            try:
                bus.write(old, bus.T.ID, new)
            except DxlError:
                pass  # the reply may already carry the new ID: verified below
            time.sleep(0.05)
            if bus.ping(new) is None:
                raise RobotError(f"ID change {old} -> {new} could not be verified")
            self._discover_all()
        j = self.joint_by_id(new)
        self.log_event("info", f"Motor ID {old} -> {new}" + (f" ({j.name})" if j else " (not used by the robot)"))

    def set_baud(self, baud, ids=None):
        baud = int(baud)
        with self._io:
            bus = self._require_bus()
            self._require_no_torque("change baud rate")
            T = bus.T
            if baud not in T.BAUD_CODES:
                raise RobotError(f"{baud} bps is not available in Protocol {bus.protocol}.0: "
                                 f"{', '.join(str(b) for b in T.BAUD_CODES)}")
            ids = [int(i) for i in ids] if ids else [j.id for j in self.joints.values() if j.online]
            if not ids:
                raise RobotError("no motor online")
            for i in ids:
                bus.write(i, T.TORQUE_ENABLE, 0, check=False)
                try:
                    bus.write(i, T.BAUD_RATE, T.BAUD_CODES[baud])
                except DxlError:
                    pass  # the reply is sent at the new rate
            time.sleep(0.05)
            bus.set_baudrate(baud)
            self.conn["baud"] = baud
            ok = [i for i in ids if bus.ping(i) is not None]
            self._discover_all()
        missing = [i for i in ids if i not in ok]
        self.log_event("info" if not missing else "warn",
                       f"Baud rate {baud}: {len(ok)} motor(s) answer" + (f", missing IDs {missing}" if missing else ""))
        return {"ok": ok, "missing": missing}

    def assign_motor(self, joint, protocol, baud, old_id):
        """Give a motor found by a scan (alone on the bus, e.g. a new one with factory ID 1 at 57600 bps)
        the ID of `joint` (assign_motor.yaml) and the baud rate of the current connection."""
        name = self._names(joint)[0]
        j = self.joints[name]
        protocol, baud, old_id = int(protocol), int(baud), int(old_id)
        with self._io:
            bus = self._require_bus()
            self._require_no_torque("assign a motor")
            T, bus_baud = bus.T, bus.baudrate
            if protocol != bus.protocol:
                raise RobotError(
                    f"this motor uses Protocol {protocol}.0 but the bus runs Protocol {bus.protocol}.0. Reconnect "
                    f"with Protocol {protocol}.0, or change the motor's protocol with ROBOTIS Dynamixel Wizard 2.0 "
                    f"(MX-64(2.0) firmware: Protocol Type, address 13; MX-64 1.0 firmware: firmware update).")
            if baud not in T.BAUD_CODES:
                raise RobotError(f"{baud} bps is not a Protocol {protocol}.0 baud rate")
            try:
                if baud != bus_baud and bus.ping(j.id) is not None:
                    raise RobotError(f"ID {j.id} is already used at {bus_baud} bps: connect only the new motor")
                bus.set_baudrate(baud)
                if bus.ping(old_id) is None:
                    raise RobotError(f"ID {old_id} does not answer at {baud} bps any more")
                bus.write(old_id, T.TORQUE_ENABLE, 0, check=False)
                if old_id != j.id:
                    if bus.ping(j.id) is not None:
                        raise RobotError(f"ID {j.id} is already used at {baud} bps: connect only the new motor")
                    try:
                        bus.write(old_id, T.ID, j.id)
                    except DxlError:
                        pass  # verified below
                    time.sleep(0.05)
                    if bus.ping(j.id) is None:
                        raise RobotError(f"ID change {old_id} -> {j.id} could not be verified")
                if baud != bus_baud:
                    try:
                        bus.write(j.id, T.BAUD_RATE, T.BAUD_CODES[bus_baud])
                    except DxlError:
                        pass  # the reply may come at the new rate: verified below
                    time.sleep(0.05)
            finally:
                bus.set_baudrate(bus_baud)
            if bus.ping(j.id) is None:
                raise RobotError(f"ID {j.id} does not answer at {bus_baud} bps after the change")
            self._discover(j)
        self.log_event("info", f"Assigned motor ID {old_id} ({baud} bps) -> {name}: ID {j.id} at {bus_baud} bps")
        return {"joint": name, "id": j.id, "baud": bus_baud}

    def led(self, dxl_id, seconds=3.0):
        with self._io:
            bus = self._require_bus()
            bus.write(int(dxl_id), bus.T.LED, 1)
            self._led_off[int(dxl_id)] = time.monotonic() + float(seconds)

    def reboot(self, dxl_id):
        dxl_id = int(dxl_id)
        with self._io:
            bus = self._require_bus()
            j = self.joint_by_id(dxl_id)
            if j and j.name in self.q_cmd:
                raise RobotError(f"{j.name} is powered; turn torque off first")
            bus.reboot(dxl_id)
            time.sleep(0.3)
            if j:
                self._discover(j)
        self.log_event("info", f"Rebooted ID {dxl_id}")

    def setup_motors(self, ids=None, multi_turn=True, return_delay_us=0):
        """EEPROM setup for Rumi: extended position (multi-turn) mode + short return delay."""
        with self._io:
            bus = self._require_bus()
            self._require_no_torque("motor setup")
            T = bus.T
            ids = [int(i) for i in ids] if ids else [j.id for j in self.joints.values() if j.online]
            delay = max(0, min(254, int(return_delay_us) // 2))
            done = []
            for i in ids:
                bus.write(i, T.TORQUE_ENABLE, 0, check=False)
                if bus.protocol == 2:
                    bus.write(i, T.OPERATING_MODE, 4 if multi_turn else 3)
                else:
                    bus.write(i, T.CW_LIMIT, 4095 if multi_turn else 0)
                    bus.write(i, T.CCW_LIMIT, 4095)
                bus.write(i, T.RETURN_DELAY, delay)
                done.append(i)
            time.sleep(0.05)
            self._discover_all()
        mode = "extended position (multi-turn)" if multi_turn else "position (single-turn)"
        self.log_event("info", f"Setup: IDs {done} -> {mode} mode, return delay {delay * 2} µs")
        return done

    def motor_info(self, dxl_id):
        with self._io:
            bus = self._require_bus()
            data, _ = bus.read_block(int(dxl_id), *bus.T.EEPROM)
            info = bus.T.decode_eeprom(data)
            info["model_name"] = model_name(info["model"])
            info["protocol"] = bus.protocol
            return info

    # ------------------------------------------------------------------ simulation helpers
    def sim_hand_pose(self, pose="zero"):
        if self.sim is None:
            raise RobotError("only available with simulated motors")
        q = self.kin.poses[pose] if isinstance(pose, str) else pose
        moved = [n for n in JOINT_ORDER if self.sim.hand_set_joint(n, q.get(n, 0.0))]
        self.log_event("info", f"[sim] robot placed by hand in '{pose}' ({len(moved)} joints without torque)")

    def sim_hand_move(self, name, delta_deg):
        if self.sim is None:
            raise RobotError("only available with simulated motors")
        name = self._names(name)[0]
        q = self.sim.joint_angle(name) + math.radians(float(delta_deg))
        if not self.sim.hand_set_joint(name, q):
            raise RobotError(f"{name} holds torque; it cannot be moved by hand")

    # ------------------------------------------------------------------ state for the UI
    def describe(self):
        """Static information: URDF, IDs, limits, poses."""
        cfg = self.cfg
        model = cfg.urdf
        def note(uj):
            if uj.name in self.joints:
                c = self.joints[uj.name].cal
                return f"ID {c.dxl_id:<3} zero {c.zero_deg:7.2f}°  dir {c.direction:+d}"
            return ""
        joints = []
        for n in JOINT_ORDER:
            uj, j = model.joints[n], self.joints[n]
            joints.append({"name": n, "leg": j.leg, "leg_title": LEG_TITLES[j.leg], "part": j.part, "id": j.id,
                           "lower": j.lower, "upper": j.upper, "axis": uj.axis, "xyz": uj.xyz, "rpy": uj.rpy,
                           "parent": uj.parent, "child": uj.child, "effort": uj.effort, "velocity": uj.velocity,
                           "damping": uj.damping, "positive": self.kin.describe_positive(n)})
        return {
            "robot": model.name, "urdf_file": cfg.urdf_path.name, "urdf_url": f"/urdf/{cfg.urdf_path.name}",
            "ids_file": str(cfg.ids_path), "calib_file": str(cfg.calib_path),
            "joints": joints, "tree": model.tree_lines(note),
            "links": [{"name": l.name, "mass": l.mass, "com": l.com, "meshes": l.meshes}
                      for l in model.links.values()],
            "total_mass": model.total_mass, "stand_height": self.kin.stand_height,
            "poses": {k: {n: v for n, v in q.items()} for k, q in self.kin.poses.items()},
            "foot_point": [0.20216, 0.0, -0.04446],
            "loads": self.kin.load_table(), "fault_actions": list(FAULT_ACTIONS),
            "balance_shift": self.kin.balance_shift, "rest_drop": self.kin.rest_drop,
        }

    def snapshot(self):
        joints = []
        q_cmd, q_target = dict(self.q_cmd), dict(self.q_target)
        bus = self.bus
        T = bus.T if bus is not None else None
        for n in JOINT_ORDER:
            j = self.joints[n]
            lo, hi = j.cmd_range()
            joints.append({
                "name": n, "id": j.id, "online": j.online, "model": model_name(j.model) if j.model else None,
                "firmware": j.firmware, "mode": j.info.get("operating_mode_name"), "turn_mode": j.turn_mode,
                "raw": j.raw, "q": j.q, "dq": j.dq, "cmd": q_cmd.get(n), "target": q_target.get(n),
                "current_a": j.current_a, "load_pct": j.load_pct, "effort": j.effort, "voltage": j.voltage,
                "temperature": j.temperature, "torque": j.torque, "moving": j.moving, "led": j.led,
                "errors": T.error_names(j.error) if T and j.error else [], "range": [lo, hi],
                "alarm": bool(j.online and (j.error or j.torque_limit == 0)),     # Clear errors applies
                "cal": j.cal.to_json(), "wrap_warning": j.wrap_warning(),
                "baud": j.info.get("baud"), "return_delay_us": j.info.get("return_delay_us"),
            })
        with self._state:
            log = list(self.log)[-120:]
            alerts = list(self.alerts)
        motion = self.motion
        dt = self.dir_test
        return {
            "t": time.time(), "connection": dict(self.conn), "hz": round(self.hz, 1), "busy": self.busy,
            "joints": joints, "motion": motion.describe() if motion else None, "alerts": alerts, "log": log,
            "calib": {"dirty": self.calib_dirty,
                      "dir_test": {k: v for k, v in dt.items() if k != "t0"} if dt else None},
            "scan": self.last_scan, "settings": dict(self.settings), "report": self.last_report,
            "bus_stats": dict(bus.stats) if bus is not None else None,
        }


def _short(names):
    names = list(names)
    return "all 12 joints" if len(names) == 12 else ", ".join(names)


def auto_port():
    ports = list_ports()
    likely = [p for p in ports if p["adapter"]] or [p for p in ports if p["vid_pid"]]
    if not likely:
        raise RobotError("No USB-RS485 adapter found. Plug it in or give the port, e.g. --port COM5 "
                         "(Windows) or --port /dev/ttyUSB0 (Linux).")
    return likely[0]["device"]
