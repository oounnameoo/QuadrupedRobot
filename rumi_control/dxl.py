"""Dynamixel MX-64(R) driver for a USB -> RS-485 adapter, on top of the official ROBOTIS dynamixel_sdk.

Both firmwares of the MX-64 are supported:
  * Protocol 1.0  MX-64T/R/AT/AR   model number 310  (factory default)
  * Protocol 2.0  MX-64(2.0)       model number 311  (after the firmware update in Dynamixel Wizard 2.0)
X-series motors share the Protocol 2.0 table and also work (their current unit differs slightly).

Differences from the SDK's GroupSyncRead / GroupBulkRead, on purpose:
  * group_read() keeps the data of every motor that answered, even if one motor is missing
    (the SDK groups drop everything, and readRx() swallows the next motor's packet);
  * the per-motor error byte (hardware alert / overload / overheating ...) is kept;
  * SDK 4.1.0 GroupBulkRead calls the Protocol 1.0 bulkReadTx() with one argument too many
    (TypeError), so the packet handler is driven directly here.
RS-485 specifics: optional echo cancelling for adapters that hear their own transmission, and a
check of the FTDI latency timer (16 ms by default, the main limit on loop rate).
"""
from __future__ import annotations

import sys
import threading
import time
from collections import namedtuple
from pathlib import Path

try:
    import dynamixel_sdk as sdk
    from dynamixel_sdk.robotis_def import BROADCAST_ID, COMM_SUCCESS
except ImportError:  # the driver reports this when a bus is opened
    sdk = None
    BROADCAST_ID, COMM_SUCCESS = 254, 0

COUNTS_PER_REV = 4096
MAX_RPM = 63.0  # MX-64 no-load speed at 12 V

MODEL_NAMES = {
    310: "MX-64", 311: "MX-64(2.0)", 29: "MX-28", 30: "MX-28(2.0)", 320: "MX-106", 321: "MX-106(2.0)",
    1020: "XM430-W350", 1030: "XM430-W210", 1120: "XM540-W270", 1130: "XM540-W150",
    1060: "XL430-W250", 1190: "XL330-M077", 1200: "XL330-M288",
}
MX64_MODELS = (310, 311)

Field = namedtuple("Field", "name addr size")


class DxlError(RuntimeError):
    pass


def to_signed(value, size):
    bits = 8 * size
    return value - (1 << bits) if value >= (1 << (bits - 1)) else value


def _u(data, off, n):
    return int.from_bytes(bytes(data[off:off + n]), "little")


def _s(data, off, n):
    return to_signed(_u(data, off, n), n)


def model_name(model):
    return MODEL_NAMES.get(model, f"model {model}") if model is not None else "?"


# ----------------------------------------------------------------------------- control tables
class P2:
    """MX-64(2.0) control table (Protocol 2.0)."""
    protocol = 2
    MODEL_NUMBER = Field("Model Number", 0, 2)
    FIRMWARE = Field("Firmware Version", 6, 1)
    ID = Field("ID", 7, 1)
    BAUD_RATE = Field("Baud Rate", 8, 1)
    RETURN_DELAY = Field("Return Delay Time", 9, 1)
    DRIVE_MODE = Field("Drive Mode", 10, 1)
    OPERATING_MODE = Field("Operating Mode", 11, 1)
    HOMING_OFFSET = Field("Homing Offset", 20, 4)
    TEMPERATURE_LIMIT = Field("Temperature Limit", 31, 1)
    VELOCITY_LIMIT = Field("Velocity Limit", 44, 4)
    MAX_POSITION = Field("Max Position Limit", 48, 4)
    MIN_POSITION = Field("Min Position Limit", 52, 4)
    TORQUE_ENABLE = Field("Torque Enable", 64, 1)
    LED = Field("LED", 65, 1)
    HW_ERROR = Field("Hardware Error Status", 70, 1)
    PROFILE_ACCELERATION = Field("Profile Acceleration", 108, 4)
    PROFILE_VELOCITY = Field("Profile Velocity", 112, 4)
    GOAL_POSITION = Field("Goal Position", 116, 4)
    PRESENT_POSITION = Field("Present Position", 132, 4)
    FAST = (116, 31)    # goal position .. present temperature, every cycle
    SLOW = (64, 7)      # torque enable .. hardware error status
    EEPROM = (0, 64)
    BAUD_CODES = {9600: 0, 57600: 1, 115200: 2, 1_000_000: 3, 2_000_000: 4, 3_000_000: 5, 4_000_000: 6}
    VELOCITY_RPM = 0.229
    CURRENT_MA = 3.36
    MODES = {0: "current", 1: "velocity", 3: "position", 4: "extended position", 5: "current-based position",
             16: "PWM"}
    HW_ERROR_BITS = {1: "input voltage", 4: "overheating", 8: "motor encoder", 16: "electrical shock",
                     32: "overload"}
    STATUS_ERRORS = {1: "result fail", 2: "instruction error", 3: "CRC error", 4: "data range error",
                     5: "data length error", 6: "data limit error", 7: "access error"}

    @staticmethod
    def decode_fast(d):
        return {"goal": _s(d, 0, 4), "moving": d[6], "pwm": _s(d, 8, 2),
                "current_a": _s(d, 10, 2) * P2.CURRENT_MA / 1000.0, "rpm": _s(d, 12, 4) * P2.VELOCITY_RPM,
                "raw": _s(d, 16, 4), "voltage": _u(d, 28, 2) * 0.1, "temperature": d[30]}

    @staticmethod
    def decode_slow(d):
        return {"torque": d[0] == 1, "led": d[1], "status_return": d[4], "hw_error": d[6]}

    @staticmethod
    def decode_eeprom(d):
        code = d[8]
        mode = d[11]
        info = {
            "model": _u(d, 0, 2), "firmware": d[6], "id": d[7], "baud_code": code,
            "baud": {v: k for k, v in P2.BAUD_CODES.items()}.get(code, {7: 4_500_000}.get(code)),
            "return_delay_us": d[9] * 2, "drive_mode": d[10], "operating_mode": mode,
            "operating_mode_name": P2.MODES.get(mode, f"mode {mode}"),
            "homing_offset": _s(d, 20, 4), "temperature_limit": d[31],
            "max_voltage": _u(d, 32, 2) * 0.1, "min_voltage": _u(d, 34, 2) * 0.1,
            "pwm_limit": _u(d, 36, 2), "current_limit_a": _u(d, 38, 2) * P2.CURRENT_MA / 1000.0,
            "velocity_limit_rpm": round(_u(d, 44, 4) * P2.VELOCITY_RPM, 1),
            "max_position": _s(d, 48, 4), "min_position": _s(d, 52, 4), "shutdown": d[63],
        }
        info["turn_mode"] = {3: "single", 4: "multi", 5: "multi"}.get(mode, "unsupported")
        info["limits"] = (info["min_position"], info["max_position"])
        info["reverse"] = bool(d[10] & 1)
        return info

    @staticmethod
    def status_problem(error):
        """Text for a status-packet error that means the instruction failed (None if it succeeded)."""
        code = error & 0x7F
        return P2.STATUS_ERRORS.get(code, f"error {code}") if code else None

    @staticmethod
    def error_names(hw_error):
        return [name for bit, name in P2.HW_ERROR_BITS.items() if hw_error & bit]


class P1:
    """MX-64 control table (Protocol 1.0)."""
    protocol = 1
    MODEL_NUMBER = Field("Model Number", 0, 2)
    FIRMWARE = Field("Firmware Version", 2, 1)
    ID = Field("ID", 3, 1)
    BAUD_RATE = Field("Baud Rate", 4, 1)
    RETURN_DELAY = Field("Return Delay Time", 5, 1)
    CW_LIMIT = Field("CW Angle Limit", 6, 2)
    CCW_LIMIT = Field("CCW Angle Limit", 8, 2)
    TORQUE_ENABLE = Field("Torque Enable", 24, 1)
    LED = Field("LED", 25, 1)
    GOAL_POSITION = Field("Goal Position", 30, 2)
    MOVING_SPEED = Field("Moving Speed", 32, 2)
    TORQUE_LIMIT = Field("Torque Limit", 34, 2)     # an alarm shutdown sets it to 0
    MAX_TORQUE = Field("Max Torque", 14, 2)         # EEPROM; copied into Torque Limit at power-up
    PRESENT_POSITION = Field("Present Position", 36, 2)
    CURRENT = Field("Current", 68, 2)
    FAST = (24, 26)    # torque enable .. punch
    EEPROM = (0, 24)
    BAUD_CODES = {9600: 207, 19200: 103, 57600: 34, 115200: 16, 500000: 3, 1_000_000: 1, 2_500_000: 251,
                  3_000_000: 252}
    SPEED_RPM = 0.114
    ERROR_BITS = {1: "input voltage", 2: "angle limit", 4: "overheating", 8: "range", 16: "checksum",
                  32: "overload", 64: "instruction"}
    FAILURE_BITS = 2 | 8 | 16 | 64   # these mean the instruction was refused

    @staticmethod
    def _signed_dir(v, unit):
        mag = v & 0x3FF
        return (-mag if v & 0x400 else mag) * unit

    @staticmethod
    def decode_fast(d):
        return {"torque": d[0] == 1, "led": d[1], "goal": _s(d, 6, 2), "torque_limit": _u(d, 10, 2),
                "raw": _s(d, 12, 2),
                "rpm": P1._signed_dir(_u(d, 14, 2), P1.SPEED_RPM),
                "load_pct": P1._signed_dir(_u(d, 16, 2), 0.1),
                "voltage": d[18] * 0.1, "temperature": d[19], "moving": d[22]}

    @staticmethod
    def baud_from_code(code):
        return {250: 2_250_000, 251: 2_500_000, 252: 3_000_000}.get(code, round(2_000_000 / (code + 1)))

    @staticmethod
    def decode_eeprom(d):
        cw, ccw = _u(d, 6, 2), _u(d, 8, 2)
        info = {
            "model": _u(d, 0, 2), "firmware": d[2], "id": d[3], "baud_code": d[4],
            "baud": P1.baud_from_code(d[4]), "return_delay_us": d[5] * 2, "cw_limit": cw, "ccw_limit": ccw,
            "temperature_limit": d[11], "min_voltage": d[12] * 0.1, "max_voltage": d[13] * 0.1,
            "max_torque": _u(d, 14, 2), "status_return": d[16], "alarm_led": d[17], "shutdown": d[18],
            "multi_turn_offset": _s(d, 20, 2), "resolution_divider": d[22],
        }
        if cw == 0 and ccw == 0:
            info["turn_mode"], info["operating_mode_name"] = "unsupported", "wheel"
        elif cw == 4095 and ccw == 4095:
            info["turn_mode"], info["operating_mode_name"] = "multi", "multi-turn"
        else:
            info["turn_mode"], info["operating_mode_name"] = "single", "joint"
        info["limits"] = (cw, ccw)
        return info

    @staticmethod
    def status_problem(error):
        bad = error & P1.FAILURE_BITS
        return ", ".join(n for b, n in P1.ERROR_BITS.items() if bad & b) if bad else None

    @staticmethod
    def error_names(error):
        return [name for bit, name in P1.ERROR_BITS.items() if error & bit]


TABLES = {1: P1, 2: P2}


# ----------------------------------------------------------------------------- serial ports / adapters
KNOWN_ADAPTERS = {
    (0x0403, 0x6014): "FTDI FT232H (ROBOTIS U2D2)",
    (0x0403, 0x6001): "FTDI FT232R (USB2Dynamixel / USB-RS485)",
    (0x0403, 0x6015): "FTDI FT-X (USB-RS485)",
    (0x0403, 0x6010): "FTDI FT2232",
    (0x0403, 0x6011): "FTDI FT4232",
    (0x1A86, 0x7523): "CH340 (USB-RS485)",
    (0x1A86, 0x55D3): "CH343 (USB-RS485)",
    (0x10C4, 0xEA60): "Silabs CP210x (USB-RS485)",
    (0x067B, 0x2303): "Prolific PL2303",
}


def list_ports():
    """Serial ports, most likely USB-RS485 adapters first."""
    try:
        from serial.tools import list_ports as lp
    except ImportError:
        return []
    out = []
    for p in lp.comports():
        adapter = KNOWN_ADAPTERS.get((p.vid, p.pid)) if p.vid is not None else None
        out.append({
            "device": p.device, "description": p.description or "",
            "vid_pid": f"{p.vid:04X}:{p.pid:04X}" if p.vid is not None else "",
            "adapter": adapter or "", "ftdi": p.vid == 0x0403,
            "latency_ms": ftdi_latency_ms(p.device) if p.vid == 0x0403 else None,
        })
    out.sort(key=lambda d: (not d["adapter"], not d["vid_pid"], d["device"]))
    return out


def ftdi_latency_ms(device):
    """FTDI latency timer in ms (Linux sysfs or Windows registry), None if unknown. 1 ms is best."""
    try:
        if sys.platform.startswith("linux"):
            p = Path(f"/sys/bus/usb-serial/devices/{Path(device).name}/latency_timer")
            return int(p.read_text().strip()) if p.exists() else None
        if sys.platform == "win32":
            import winreg
            base = r"SYSTEM\CurrentControlSet\Enum\FTDIBUS"
            with winreg.OpenKey(winreg.HKEY_LOCAL_MACHINE, base) as key:
                i = 0
                while True:
                    try:
                        sub = winreg.EnumKey(key, i)
                    except OSError:
                        break
                    i += 1
                    try:
                        with winreg.OpenKey(key, sub + r"\0000\Device Parameters") as params:
                            if str(winreg.QueryValueEx(params, "PortName")[0]).upper() == device.upper():
                                return int(winreg.QueryValueEx(params, "LatencyTimer")[0])
                    except OSError:
                        continue
    except Exception:
        return None
    return None


if sdk is not None:
    class RumiPortHandler(sdk.PortHandler):
        """PortHandler that can swallow the local echo of USB-RS485 adapters that hear themselves."""
        echo = False

        def writePort(self, packet):
            data = bytes(packet)
            n = self.ser.write(data)
            if self.echo and n:
                deadline = time.perf_counter() + 0.02 + len(data) * 10.0 / self.baudrate
                got = 0
                while got < len(data) and time.perf_counter() < deadline:
                    got += len(self.ser.read(len(data) - got))
            return n
else:  # pragma: no cover
    RumiPortHandler = None


# ----------------------------------------------------------------------------- the bus
class DxlBus:
    """One RS-485 bus (one serial port). All access is serialised by self.lock."""

    def __init__(self, port_name, baudrate=57600, protocol=2, port_handler=None, echo=False):
        if sdk is None:
            raise DxlError("dynamixel_sdk is not installed:  pip install dynamixel-sdk")
        self.port_name = port_name
        self.port = port_handler if port_handler is not None else RumiPortHandler(port_name)
        self.port.echo = bool(echo)
        self.lock = threading.RLock()
        self.baudrate = int(baudrate)
        self.is_open = False
        self.stats = {"reads": 0, "missed": 0}
        self.set_protocol(protocol)

    # -- port
    def set_protocol(self, protocol):
        self.protocol = 2 if int(protocol) == 2 else 1
        self.T = TABLES[self.protocol]
        self.ph = sdk.PacketHandler(float(self.protocol))

    @property
    def echo(self):
        return self.port.echo

    @echo.setter
    def echo(self, value):
        self.port.echo = bool(value)

    def open(self):
        with self.lock:
            self._set_baud(self.baudrate)
            self.is_open = True

    def _set_baud(self, baud):
        try:
            ok = self.port.setBaudRate(int(baud))
        except Exception as e:
            raise DxlError(f"cannot open {self.port_name}: {e}") from e
        if not ok:
            raise DxlError(f"baud rate {baud} is not supported by dynamixel_sdk")
        self.baudrate = int(baud)

    def set_baudrate(self, baud):
        with self.lock:
            self._set_baud(baud)

    def close(self):
        with self.lock:
            if self.is_open:
                try:
                    self.port.closePort()
                except Exception:
                    pass
            self.is_open = False

    def detect_echo(self):
        """True if the adapter echoes what it sends (local echo on the RS-485 pair)."""
        with self.lock:
            if self.protocol == 2:
                pkt = [0xFF, 0xFF, 0xFD, 0x00, 0xFC, 0x03, 0x00, 0x01]
                crc = self.ph.updateCRC(0, pkt, len(pkt))
                pkt += [crc & 0xFF, crc >> 8]
            else:
                pkt = [0xFF, 0xFF, 0xFC, 0x02, 0x01]
                pkt.append(~sum(pkt[2:]) & 0xFF)
            ser = self.port.ser
            ser.reset_input_buffer()
            ser.write(bytes(pkt))
            deadline = time.perf_counter() + 0.03 + len(pkt) * 10.0 / self.baudrate
            got = bytearray()
            while time.perf_counter() < deadline and len(got) < len(pkt):
                got += ser.read(64)
            time.sleep(0.005)
            got += ser.read(256)
            ser.reset_input_buffer()
            return bytes(got[:len(pkt)]) == bytes(pkt)

    # -- single motor
    def ping(self, dxl_id):
        """Model number, or None if nothing answered."""
        with self.lock:
            model, result, _ = self.ph.ping(self.port, dxl_id)
        return model if result == COMM_SUCCESS else None

    def read(self, dxl_id, field, signed=False):
        with self.lock:
            data, result, error = self.ph.readTxRx(self.port, dxl_id, field.addr, field.size)
        if result != COMM_SUCCESS or len(data) != field.size:
            raise DxlError(f"ID {dxl_id}: reading {field.name} failed ({self.ph.getTxRxResult(result)})")
        value = int.from_bytes(bytes(data), "little")
        return to_signed(value, field.size) if signed else value

    def read_block(self, dxl_id, addr, length):
        with self.lock:
            data, result, error = self.ph.readTxRx(self.port, dxl_id, addr, length)
        if result != COMM_SUCCESS or len(data) != length:
            raise DxlError(f"ID {dxl_id}: reading {length} bytes at {addr} failed ({self.ph.getTxRxResult(result)})")
        return bytes(data), error

    def write(self, dxl_id, field, value, check=True):
        """Write and wait for the status packet. Returns the status error byte."""
        data = list((int(value) & ((1 << (8 * field.size)) - 1)).to_bytes(field.size, "little"))
        with self.lock:
            result, error = self.ph.writeTxRx(self.port, dxl_id, field.addr, field.size, data)
        if result != COMM_SUCCESS:
            raise DxlError(f"ID {dxl_id}: writing {field.name}={value} failed ({self.ph.getTxRxResult(result)})")
        problem = self.T.status_problem(error) if check else None
        if problem:
            raise DxlError(f"ID {dxl_id}: writing {field.name}={value} refused: {problem}")
        return error

    def write_no_reply(self, dxl_id, field, value):
        """Write without waiting for a status packet (used for broadcast, e.g. emergency stop)."""
        data = list((int(value) & ((1 << (8 * field.size)) - 1)).to_bytes(field.size, "little"))
        with self.lock:
            return self.ph.writeTxOnly(self.port, dxl_id, field.addr, field.size, data)

    def reboot(self, dxl_id):
        if self.protocol != 2:
            raise DxlError("reboot is a Protocol 2.0 instruction (power-cycle a Protocol 1.0 motor instead)")
        with self.lock:
            result, error = self.ph.reboot(self.port, dxl_id)
        if result != COMM_SUCCESS:
            raise DxlError(f"ID {dxl_id}: reboot failed ({self.ph.getTxRxResult(result)})")

    # -- groups
    def group_read(self, ids, block):
        """Sync read (2.0) / bulk read (1.0) of `block` = (addr, length) from many motors.
        Returns {id: (bytes, error_byte)} for the motors that answered and (None, 0) for the others."""
        addr, length = block
        ids = list(ids)
        out = {i: (None, 0) for i in ids}
        if not ids:
            return out
        with self.lock:
            if self.protocol == 2:
                result = self.ph.syncReadTx(self.port, addr, length, ids, len(ids), False)
            else:
                param = []
                for i in ids:
                    param += [length, i, addr]
                result = self.ph.bulkReadTx(self.port, param, len(param))
            if result != COMM_SUCCESS:
                self.port.is_using = False
                return out
            pending = set(ids)
            while pending:
                if self.protocol == 2:
                    pkt, result = self.ph.rxPacket(self.port, False)
                    first = 9          # header(4) id len(2) instruction error, then data
                else:
                    pkt, result = self.ph.rxPacket(self.port)
                    first = 5          # header(2) id len error, then data
                if result != COMM_SUCCESS:
                    break
                pid = pkt[4] if self.protocol == 2 else pkt[2]
                if pid in pending:
                    data = bytes(pkt[first:first + length])
                    if len(data) == length:
                        out[pid] = (data, pkt[8] if self.protocol == 2 else pkt[4])
                        pending.discard(pid)
            self.port.is_using = False
        self.stats["reads"] += len(ids)
        self.stats["missed"] += sum(1 for v in out.values() if v[0] is None)
        return out

    def sync_write(self, field, values):
        """Write one field on many motors in one packet (no status packets)."""
        if not values:
            return
        mask = (1 << (8 * field.size)) - 1
        param = []
        for dxl_id, value in values.items():
            param += [dxl_id] + list((int(value) & mask).to_bytes(field.size, "little"))
        with self.lock:
            result = self.ph.syncWriteTxOnly(self.port, field.addr, field.size, param, len(param))
        if result != COMM_SUCCESS:
            raise DxlError(f"sync write of {field.name} failed ({self.ph.getTxRxResult(result)})")

    # -- discovery
    def scan(self, ids=range(0, 253)):
        """{id: {"model", "firmware"}} at the current protocol and baud rate."""
        ids = list(ids)
        found = {}
        if self.protocol == 2 and len(ids) > 24:
            with self.lock:
                data, _ = self.ph.broadcastPing(self.port)
            for dxl_id, (model, fw) in (data or {}).items():
                if dxl_id in ids:
                    found[dxl_id] = {"model": model, "firmware": fw}
            return found
        for dxl_id in ids:
            model = self.ping(dxl_id)
            if model is not None:
                try:
                    fw = self.read(dxl_id, self.T.FIRMWARE)
                except DxlError:
                    fw = None
                found[dxl_id] = {"model": model, "firmware": fw}
        return found
