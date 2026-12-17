"""Simulated MX-64 motors behind a fake serial port.

The simulation sits *below* dynamixel_sdk: it parses real Protocol 1.0 / 2.0 instruction packets
and answers with real status packets (checksum, CRC, byte stuffing), so `--sim` exercises exactly the
code path used with the USB-RS485 adapter.  Each motor only answers at its own baud rate and protocol,
EEPROM is write-protected while torque is on (Protocol 2.0), single-turn position mode cannot cross the
0/4095 boundary, ID/baud changes take effect after the status packet - like the real thing.

Each motor is a position loop with the MX-64 gain (full output at about 12 degrees of error) against an
external torque: the robot's own weight when the world has gravity (static load from the URDF, standing on
four feet) plus whatever a test pushes with. It sags under load, its current and PWM rise, it heats up, and
after 1.5 s at full output it trips with an overload error like the real firmware (torque off on Protocol
2.0, Torque Limit 0 on Protocol 1.0).
"""
from __future__ import annotations

import math
import random
import threading
import time

from .dxl import MAX_RPM, P1, P2, RumiPortHandler, to_signed
from .kinematics import JOINT_ORDER

COUNTS_PER_RAD = 4096 / (2 * math.pi)
STALL_NM = 6.0          # MX-64 at 12 V: stall torque ...
STALL_A = 4.1           # ... and stall current
OVERLOAD_S = 1.5        # full output for this long -> overload error (simulated firmware)


def crc16(data):
    """Dynamixel Protocol 2.0 CRC (CRC-16/BUYPASS, poly 0x8005)."""
    crc = 0
    for b in data:
        crc ^= b << 8
        for _ in range(8):
            crc = ((crc << 1) ^ 0x8005) & 0xFFFF if crc & 0x8000 else (crc << 1) & 0xFFFF
    return crc


def stuff(body):
    out = bytearray()
    for b in body:
        out.append(b)
        if out[-3:] == b"\xff\xff\xfd":
            out.append(0xFD)
    return bytes(out)


def unstuff(body):
    out = bytearray()
    i = 0
    while i < len(body):
        out.append(body[i])
        if out[-3:] == b"\xff\xff\xfd" and i + 1 < len(body) and body[i + 1] == 0xFD:
            i += 1
        i += 1
    return bytes(out)


class SimMotor:
    def __init__(self, dxl_id, protocol=2, baud=1_000_000, position=2048.0, model=None):
        self.protocol = protocol
        self.T = P2 if protocol == 2 else P1
        self.mem = bytearray(256)
        self.pos = float(position)      # true shaft angle in encoder counts (continuous)
        self.turn_base = 0
        self.vel = 0.0
        self.err = 0.0
        self.out = 0.0                  # output in % of full PWM, + drives towards higher counts
        self.sat_t = 0.0                # how long the output has been at its limit (s)
        self.gravity_nm = 0.0           # external torque on the shaft (+ pushes towards higher counts) ...
        self.extra_nm = 0.0             # ... from the robot's weight and from SimWorld.push()
        self.temperature = 29.0 + random.random() * 3
        self.supply_v = 12.1            # input voltage (SimWorld.set_supply)
        self.fault = 0                  # hardware error bits (Protocol 2.0 layout)
        self.pending = {}
        self.t = time.monotonic()
        if protocol == 2:
            self._init_p2(dxl_id, baud, model or 311)
        else:
            self._init_p1(dxl_id, baud, model or 310)
        self.power_on()

    # -- memory
    def get(self, addr, size, signed=False):
        v = int.from_bytes(self.mem[addr:addr + size], "little")
        return to_signed(v, size) if signed else v

    def put(self, addr, size, value):
        self.mem[addr:addr + size] = (int(value) & ((1 << (8 * size)) - 1)).to_bytes(size, "little")

    def _init_p2(self, dxl_id, baud, model):
        for addr, size, value in [(0, 2, model), (6, 1, 46), (7, 1, dxl_id), (8, 1, P2.BAUD_CODES[baud]),
                                  (9, 1, 250), (10, 1, 0), (11, 1, 3), (12, 1, 255), (13, 1, 2), (24, 4, 10),
                                  (31, 1, 80), (32, 2, 160), (34, 2, 95), (36, 2, 885), (38, 2, 1941),
                                  (40, 4, 32767), (44, 4, 285), (48, 4, 4095), (52, 4, 0), (63, 1, 52),
                                  (68, 1, 2), (76, 2, 1920), (78, 2, 100), (84, 2, 850)]:
            self.put(addr, size, value)

    def _init_p1(self, dxl_id, baud, model):
        for addr, size, value in [(0, 2, model), (2, 1, 41), (3, 1, dxl_id), (4, 1, P1.BAUD_CODES[baud]),
                                  (5, 1, 250), (6, 2, 0), (8, 2, 4095), (11, 1, 80), (12, 1, 60), (13, 1, 160),
                                  (14, 2, 1023), (16, 1, 2), (17, 1, 36), (18, 1, 36), (22, 1, 1),
                                  (28, 1, 32), (34, 2, 1023), (68, 2, 2048)]:
            self.put(addr, size, value)

    # -- state
    @property
    def id(self):
        return self.mem[self.T.ID.addr]

    @property
    def baud(self):
        code = self.mem[self.T.BAUD_RATE.addr]
        if self.protocol == 2:
            return {v: k for k, v in P2.BAUD_CODES.items()}.get(code)
        return {v: k for k, v in P1.BAUD_CODES.items()}.get(code, P1.baud_from_code(code))

    @property
    def multi_turn(self):
        if self.protocol == 2:
            return self.mem[11] in (4, 5)
        return self.get(6, 2) == 4095 and self.get(8, 2) == 4095

    @property
    def torque(self):
        return self.mem[self.T.TORQUE_ENABLE.addr] == 1

    def reading(self):
        if self.multi_turn:
            return int(round(self.pos - self.turn_base))
        return int(round(self.pos)) % 4096

    def power_on(self):
        """Power-up / reboot: torque off, a multi-turn reading restarts inside one turn."""
        self.turn_base = 4096 * math.floor(round(self.pos) / 4096)
        self.mem[self.T.TORQUE_ENABLE.addr] = 0
        self.put(self.T.GOAL_POSITION.addr, self.T.GOAL_POSITION.size, self.reading())
        self.update(time.monotonic())

    def reboot(self):
        self.fault = 0
        self.sat_t = 0.0
        self.power_on()

    def powered(self):
        """Holding torque: Torque Enable on, and no alarm shutdown (Protocol 1.0 sets Torque Limit to 0)."""
        if not self.torque:
            return False
        if self.protocol == 2:
            return not self.fault & self.mem[63]
        return self.get(34, 2) > 0

    def out_limit(self):
        """Largest output in % of full PWM: PWM Limit (Protocol 2.0) or Torque Limit (Protocol 1.0)."""
        if self.protocol == 2:
            return min(100.0, self.get(36, 2) / 885.0 * 100.0)
        return min(100.0, self.get(34, 2) / 1023.0 * 100.0)

    def gain(self):
        """Position loop gain in % output per count: factory gains give full output at about 133 counts (12°)."""
        if self.protocol == 2:
            return self.get(84, 2) / 128.0 / 885.0 * 100.0
        return self.mem[28] / 32.0 * 0.75

    def update(self, now):
        dt = min(max(now - self.t, 0.0), 0.25)
        self.t = now
        T = self.T
        if dt > 0:
            if self.powered():
                goal = self.get(T.GOAL_POSITION.addr, T.GOAL_POSITION.size, signed=True)
                base = self.turn_base if self.multi_turn else self.pos - self.pos % 4096
                if self.protocol == 2:
                    rpm = self.get(112, 4) * P2.VELOCITY_RPM
                else:
                    rpm = self.get(32, 2) * P1.SPEED_RPM
                rpm = MAX_RPM if rpm <= 0 else min(rpm, MAX_RPM)
                vmax = rpm / 60.0 * 4096.0
                k, lim = self.gain(), self.out_limit()
                ext = self.gravity_nm + self.extra_nm
                need = -ext / STALL_NM * 100.0                  # output that holds the external torque
                if abs(need) <= lim and k > 0:                  # settles short of the goal (P loop sags)
                    step = max(-vmax * dt, min(vmax * dt, goal - need / k - (self.pos - base)))
                else:                                           # too heavy: pushed back
                    step = math.copysign(min(vmax, 20.0 * (abs(need) - lim)) * dt, ext)
                self.pos += step
                self.vel = step / dt
                self.err = goal - (self.pos - base)
                self.out = max(-lim, min(lim, k * self.err))
            else:
                self.vel = self.err = self.out = 0.0
            if self.powered() and abs(self.out) >= 0.99 * self.out_limit() > 0:
                self.sat_t += dt
                if self.sat_t >= OVERLOAD_S:
                    self.fault |= 32
            else:
                self.sat_t = 0.0
            self.temperature += dt * (0.8 * abs(self.out) / 100.0 - 0.004 * (self.temperature - 30.0))
            if self.temperature >= self.mem[31 if self.protocol == 2 else 11]:
                self.fault |= 4
        if self.protocol == 2:
            if self.fault & self.mem[63]:                       # Shutdown: torque off
                self.mem[T.TORQUE_ENABLE.addr] = 0
        elif self.fault & self.mem[18]:                         # Alarm Shutdown: Torque Limit 0
            self.put(34, 2, 0)
        self._write_present()

    def _write_present(self):
        rpm = self.vel / 4096.0 * 60.0
        if self.powered():
            current_ma = math.copysign(90.0 + STALL_A * 10.0 * abs(self.out), self.out) + random.uniform(-15, 15)
        else:
            current_ma = random.uniform(-5, 5)
        volts = self.supply_v + random.uniform(-0.05, 0.05)
        if self.protocol == 2:
            self.put(122, 1, 1 if abs(self.vel) > 5 else 0)
            self.put(124, 2, round(self.out / 100.0 * 885))
            self.put(126, 2, round(current_ma / P2.CURRENT_MA))
            self.put(128, 4, round(rpm / P2.VELOCITY_RPM))
            self.put(132, 4, self.reading())
            self.put(144, 2, round(volts * 10))
            self.put(146, 1, round(self.temperature))
            self.put(70, 1, self.fault)
        else:
            def enc(value, unit):
                mag = min(1023, round(abs(value) / unit))
                return mag | (0x400 if value < 0 else 0)
            self.put(36, 2, self.reading())
            self.put(38, 2, enc(rpm, P1.SPEED_RPM))
            self.put(40, 2, enc(self.out, 0.1))
            self.put(42, 1, round(volts * 10))
            self.put(43, 1, round(self.temperature))
            self.put(46, 1, 1 if abs(self.vel) > 5 else 0)
            self.put(68, 2, 2048 + round(current_ma / 4.5))

    # -- instructions
    def status_bits(self):
        """Error byte of a status packet for an instruction that succeeded."""
        if self.protocol == 2:
            return 0x80 if self.fault else 0
        return (4 if self.fault & 4 else 0) | (32 if self.fault & 32 else 0) | (1 if self.fault & 1 else 0)

    def read(self, addr, n):
        return bytes(self.mem[addr:addr + n])

    def write(self, addr, data):
        """Apply a WRITE. Returns the status error byte."""
        n = len(data)
        if self.protocol == 2:
            if addr < 64 and self.torque:
                return 7 | self.status_bits()                    # access error: EEPROM locked
            if addr < 7 or (addr <= 70 < addr + n) or (addr <= 146 and addr + n > 122):
                return 7 | self.status_bits()                    # read-only area
            if addr <= 64 < addr + n and data[64 - addr] == 1 and self.fault & self.mem[63]:
                return 1 | self.status_bits()                    # result fail: hardware error present
            if addr <= 116 < addr + n and not self.multi_turn:
                goal = to_signed(int.from_bytes(bytes(data[116 - addr:120 - addr]), "little"), 4)
                if not self.get(52, 4) <= goal <= self.get(48, 4):
                    return 6 | self.status_bits()                # data limit error
        else:
            if addr < 3 or (addr <= 36 < addr + n):
                return 8 | self.status_bits()                    # range error: read-only
            if addr <= 30 < addr + n and not self.multi_turn:
                goal = to_signed(int.from_bytes(bytes(data[30 - addr:32 - addr]), "little"), 2)
                if not self.get(6, 2) <= goal <= self.get(8, 2):
                    return 2 | self.status_bits()                # angle limit error
        id_addr, baud_addr = self.T.ID.addr, self.T.BAUD_RATE.addr
        mode_before = self.multi_turn
        for k, b in enumerate(data):
            a = addr + k
            if a in (id_addr, baud_addr):
                self.pending[a] = b                              # applies after the status packet
            else:
                self.mem[a] = b
        if self.multi_turn != mode_before:
            self.power_on()
        if self.protocol == 1 and addr <= 34 < addr + n and self.get(34, 2) > 0:
            self.fault, self.sat_t = 0, 0.0                      # torque given back: alarm cleared (re-trips if
        return self.status_bits()                                # the cause is still there)

    def apply_pending(self):
        for a, b in self.pending.items():
            self.mem[a] = b
        self.pending.clear()

    def status2(self, params=b"", err=None):
        err = self.status_bits() if err is None else err
        body = stuff(bytes([0x55, err]) + bytes(params))
        length = len(body) + 2
        pkt = bytes([0xFF, 0xFF, 0xFD, 0x00, self.id, length & 0xFF, length >> 8]) + body
        crc = crc16(pkt)
        return pkt + bytes([crc & 0xFF, crc >> 8])

    def status1(self, params=b"", err=None):
        err = self.status_bits() if err is None else err
        body = [self.id, len(params) + 2, err] + list(params)
        return bytes([0xFF, 0xFF] + body + [~sum(body) & 0xFF])


class SimWorld:
    """The bus: all simulated motors plus the fake adapter's behaviour (echo)."""

    def __init__(self, motors, echo=False, kin=None, gravity=False):
        self.motors = list(motors)
        self.echo = echo
        self.lock = threading.Lock()
        self.buf = bytearray()
        self.truth = {}          # joint -> (motor, zero_raw, direction, gear) of the simulated robot
        self.kin = kin           # QuadrupedKinematics, for the weight of the robot
        self.gravity = gravity   # the robot stands on the floor and its motors carry its weight
        self._t_gravity = 0.0

    def _on_bus(self, protocol, baud):
        return [m for m in self.motors if m.protocol == protocol and m.baud == baud]

    def _apply_gravity(self):
        """Static joint torques of the robot standing on its four feet, as external torques on the motors."""
        q = {name: self.joint_angle(name) for name in self.truth}
        tau = self.kin.static_load(q)["torque"]
        for name, (m, zero_raw, direction, gear) in self.truth.items():
            m.gravity_nm = -tau[name] * direction / gear

    def handle(self, data, baud):
        with self.lock:
            now = time.monotonic()
            if self.gravity and self.kin is not None and self.truth and now - self._t_gravity >= 0.05:
                self._t_gravity = now
                self._apply_gravity()
            for m in self.motors:
                m.update(now)
            out = bytearray(data if self.echo else b"")
            self.buf += data
            while len(self.buf) >= 2:
                if self.buf[0] != 0xFF or self.buf[1] != 0xFF:
                    del self.buf[0]
                    continue
                if len(self.buf) >= 4 and self.buf[2] == 0xFD and self.buf[3] == 0x00:
                    if len(self.buf) < 7:
                        break
                    total = 7 + (self.buf[5] | self.buf[6] << 8)
                    if len(self.buf) < total:
                        break
                    pkt = bytes(self.buf[:total])
                    del self.buf[:total]
                    out += self._p2(pkt, baud)
                else:
                    if len(self.buf) < 4:
                        break
                    total = 4 + self.buf[3]
                    if len(self.buf) < total:
                        break
                    pkt = bytes(self.buf[:total])
                    del self.buf[:total]
                    out += self._p1(pkt, baud)
            return bytes(out)

    def _p2(self, pkt, baud):
        if crc16(pkt[:-2]) != (pkt[-2] | pkt[-1] << 8):
            return b""
        dxl_id = pkt[4]
        body = unstuff(pkt[7:-2])
        inst, prm = body[0], body[1:]
        motors = self._on_bus(2, baud)
        target = sorted(motors, key=lambda m: m.id) if dxl_id == 254 else [m for m in motors if m.id == dxl_id]
        u16 = lambda off: prm[off] | prm[off + 1] << 8
        out = bytearray()
        if inst == 0x01:                                        # PING
            for m in target:
                out += m.status2(m.read(0, 2) + bytes([m.mem[6]]))
        elif inst == 0x02 and dxl_id != 254:                    # READ
            for m in target:
                if m.mem[68] >= 1:
                    out += m.status2(m.read(u16(0), u16(2)))
        elif inst == 0x03:                                      # WRITE
            for m in target:
                err = m.write(u16(0), prm[2:])
                if dxl_id != 254 and m.mem[68] >= 2:
                    out += m.status2(err=err)
                m.apply_pending()
        elif inst == 0x08:                                      # REBOOT
            for m in target:
                if dxl_id != 254:
                    out += m.status2()
                m.reboot()
        elif inst == 0x82:                                      # SYNC READ
            addr, n = u16(0), u16(2)
            for i in prm[4:]:
                for m in motors:
                    if m.id == i:
                        out += m.status2(m.read(addr, n))
        elif inst == 0x83:                                      # SYNC WRITE
            addr, n = u16(0), u16(2)
            rest = prm[4:]
            for k in range(0, len(rest) - n, n + 1):
                for m in motors:
                    if m.id == rest[k]:
                        m.write(addr, rest[k + 1:k + 1 + n])
                        m.apply_pending()
        elif inst == 0x92:                                      # BULK READ
            for k in range(0, len(prm) - 4, 5):
                i, addr, n = prm[k], u16(k + 1), u16(k + 3)
                for m in motors:
                    if m.id == i:
                        out += m.status2(m.read(addr, n))
        elif dxl_id != 254:
            for m in target:
                out += m.status2(err=2)                          # instruction error
        return bytes(out)

    def _p1(self, pkt, baud):
        if (~sum(pkt[2:-1]) & 0xFF) != pkt[-1]:
            return b""
        dxl_id, inst, prm = pkt[2], pkt[4], pkt[5:-1]
        motors = self._on_bus(1, baud)
        target = [m for m in motors if m.id == dxl_id] if dxl_id != 254 else motors
        out = bytearray()
        if inst == 0x01 and dxl_id != 254:                      # PING
            for m in target:
                out += m.status1()
        elif inst == 0x02 and dxl_id != 254:                    # READ
            for m in target:
                if m.mem[16] >= 1:
                    out += m.status1(m.read(prm[0], prm[1]))
        elif inst == 0x03:                                      # WRITE
            for m in target:
                err = m.write(prm[0], prm[1:])
                if dxl_id != 254 and m.mem[16] >= 2:
                    out += m.status1(err=err)
                m.apply_pending()
        elif inst == 0x83:                                      # SYNC WRITE
            addr, n = prm[0], prm[1]
            rest = prm[2:]
            for k in range(0, len(rest) - n, n + 1):
                for m in motors:
                    if m.id == rest[k]:
                        m.write(addr, rest[k + 1:k + 1 + n])
                        m.apply_pending()
        elif inst == 0x92:                                      # BULK READ: 0x00, (len, id, addr)...
            for k in range(1, len(prm) - 2, 3):
                n, i, addr = prm[k], prm[k + 1], prm[k + 2]
                for m in motors:
                    if m.id == i:
                        out += m.status1(m.read(addr, n))
        elif dxl_id != 254:
            for m in target:
                out += m.status1(err=64 | m.status_bits())       # instruction error
        return bytes(out)

    # -- helpers to play "hand" and "fault" on the simulated robot
    def hand_set_joint(self, joint, q):
        """Move a joint by hand to angle q (rad). Ignored while its motor holds torque."""
        with self.lock:
            m, zero_raw, direction, gear = self.truth[joint]
            if m.powered():
                return False
            target = zero_raw + direction * q * gear * COUNTS_PER_RAD
            m.pos = target + 4096 * round((m.pos - target) / 4096)   # same turn as now
            m._write_present()
            return True

    def joint_angle(self, joint):
        m, zero_raw, direction, gear = self.truth[joint]
        d = (m.pos - zero_raw + 2048) % 4096 - 2048
        return direction * d / (gear * COUNTS_PER_RAD)

    def inject_fault(self, dxl_id, bits=32):
        with self.lock:
            for m in self.motors:
                if m.id == dxl_id:
                    m.fault |= bits

    def set_supply(self, volts):
        """Input voltage of every motor, e.g. a sagging battery."""
        with self.lock:
            for m in self.motors:
                m.supply_v = float(volts)

    def push(self, joint, torque_nm):
        """External torque on a joint (N·m, + = the joint's positive direction), e.g. a leg pressed against
        an obstacle. 0 removes it. More than the stall torque (6 N·m) drives the motor backwards."""
        with self.lock:
            m, zero_raw, direction, gear = self.truth[joint]
            m.extra_nm = float(torque_nm) * direction / gear


class SimSerial:
    """Stands in for serial.Serial: writes go to the simulated bus, answers come back to read()."""

    def __init__(self, world, baudrate):
        self.world = world
        self.baudrate = baudrate
        self._rx = bytearray()
        self.is_open = True

    def write(self, data):
        data = bytes(data)
        self._rx += self.world.handle(data, self.baudrate)
        return len(data)

    def read(self, n=1):
        out = bytes(self._rx[:n])
        del self._rx[:n]
        return out

    @property
    def in_waiting(self):
        return len(self._rx)

    def reset_input_buffer(self):
        self._rx.clear()

    def flush(self):
        pass

    def close(self):
        self.is_open = False


if RumiPortHandler is not None:
    class SimPortHandler(RumiPortHandler):
        def __init__(self, world):
            super().__init__("SIM")
            self.world = world

        def setupPort(self, cflag_baud):
            if self.is_open:
                self.closePort()
            self.ser = SimSerial(self.world, self.baudrate)
            self.is_open = True
            self.tx_time_per_byte = (1000.0 / self.baudrate) * 10.0
            return True
else:  # pragma: no cover
    SimPortHandler = None


def build_sim_world(cfg, protocol=2, baud=1_000_000, mode="single", pose=None, echo=False, seed=7, kin=None,
                    gravity=False):
    """One simulated motor per joint. The simulated robot's true calibration is the one in
    joint_mapping.json, and it starts lying in the zero pose (legs folded) with a few degrees of play.
    gravity: the motors carry the robot's weight (needs kin, a QuadrupedKinematics; made here if missing)."""
    if gravity and kin is None:
        from .kinematics import QuadrupedKinematics
        kin = QuadrupedKinematics(cfg.urdf)
    rng = random.Random(seed)
    motors, truth = [], {}
    for name in JOINT_ORDER:
        c = cfg.cal[name]
        q = pose[name] if pose and name in pose else rng.uniform(-0.04, 0.04)
        raw = c.zero_raw + c.direction * q * c.gear_ratio * COUNTS_PER_RAD
        m = SimMotor(c.dxl_id, protocol=protocol, baud=baud, position=raw)
        if mode == "multi":
            if protocol == 2:
                m.mem[11] = 4
            else:
                m.put(6, 2, 4095)
                m.put(8, 2, 4095)
            m.power_on()
        motors.append(m)
        truth[name] = (m, c.zero_raw, c.direction, c.gear_ratio)
    world = SimWorld(motors, echo=echo, kin=kin, gravity=gravity)
    world.truth = truth
    return world
