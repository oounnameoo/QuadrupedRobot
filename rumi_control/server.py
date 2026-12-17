"""Web dashboard for Rumi (standard library only).

    python -m rumi_control dashboard            -> http://127.0.0.1:8000
    python -m rumi_control dashboard --sim      (simulated motors, no hardware)

GET  /api/info     static robot description (URDF tree, joints, IDs, poses)
GET  /api/state    live snapshot          GET /api/stream  the same, pushed 10x per second (SSE)
GET  /api/ports    serial ports / USB-RS485 adapters
POST /api/<cmd>    commands (JSON body). Requires header X-Rumi: 1, which a foreign web page cannot send.
"""
from __future__ import annotations

import json
import math
import re
import threading
import time
import traceback
import webbrowser
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import unquote, urlparse

from .dxl import DxlError, list_ports
from .robot import Robot, RobotError

WEB_DIR = Path(__file__).resolve().parent / "web"
MIME = {".html": "text/html; charset=utf-8", ".js": "text/javascript; charset=utf-8", ".css": "text/css; charset=utf-8",
        ".json": "application/json", ".urdf": "application/xml", ".xml": "application/xml", ".stl": "model/stl",
        ".obj": "text/plain", ".png": "image/png", ".svg": "image/svg+xml", ".ico": "image/x-icon"}
R = math.radians
THREE_VERSION = "0.170.0"     # three.js for the 3-D view: web/vendor/three/ if present, else this CDN
THREE_CDN = f"https://cdn.jsdelivr.net/npm/three@{THREE_VERSION}/"


def _f(body, key, default=0.0):
    v = body.get(key, default)
    return default if v is None or v == "" else float(v)


def _body(r, b):
    height = _f(b, "height_cm", 0.0) / 100.0
    r.body_pose(height=height or None, x=_f(b, "x_cm") / 100, y=_f(b, "y_cm") / 100, roll=R(_f(b, "roll")),
                pitch=R(_f(b, "pitch")), yaw=R(_f(b, "yaw")), duration=_f(b, "duration", 0.8))


def _connect(r, b):
    proto = b.get("protocol") or None
    baud = b.get("baud") or None
    return r.connect(port=b.get("port") or None, baud=int(baud) if baud else None,
                     protocol=int(proto) if proto else None, sim=bool(b.get("sim")),
                     sim_options=b.get("sim_options"), echo=b.get("echo"), require_motor=False)


COMMANDS = {
    "connect": _connect,
    "disconnect": lambda r, b: r.disconnect(),
    "torque": lambda r, b: r.torque_on(b.get("joints")) if b.get("on") else r.torque_off(b.get("joints")),
    "estop": lambda r, b: r.estop(),
    "pose": lambda r, b: r.go_to_pose(b["name"], _f(b, "duration", 2.0)),
    "targets": lambda r, b: r.set_targets({n: R(float(v)) for n, v in b["deg"].items()}),
    "body": _body,
    "gait_start": lambda r, b: r.gait_start(vx=_f(b, "vx_cm") / 100, vy=_f(b, "vy_cm") / 100, wz=R(_f(b, "wz_deg")),
                                            period=_f(b, "period", 0.5), step_height=_f(b, "step_cm", 4.0) / 100),
    "gait_set": lambda r, b: r.gait_set(vx=_f(b, "vx_cm") / 100, vy=_f(b, "vy_cm") / 100, wz=R(_f(b, "wz_deg"))),
    "gait_stop": lambda r, b: r.gait_stop(),
    "lie_down": lambda r, b: r.lie_down(),
    "clear_errors": lambda r, b: r.clear_errors(),
    "calib_capture": lambda r, b: r.calib_capture(b.get("joints"), {n: R(float(v)) for n, v in
                                                                     (b.get("reference_deg") or {}).items()}),
    "calib_dir_test": lambda r, b: r.calib_direction_test(b["joint"]),
    "calib_dir_cancel": lambda r, b: r.calib_direction_cancel(),
    "calib_set": lambda r, b: r.calib_set(b["joint"], zero_deg=b.get("zero_deg"), direction=b.get("direction"),
                                          calibrated=b.get("calibrated")),
    "calib_save": lambda r, b: r.calib_save(),
    "calib_reload": lambda r, b: r.calib_reload(),
    "scan": lambda r, b: r.scan(protocols=tuple(int(p) for p in b.get("protocols", (2, 1))),
                                bauds=[int(x) for x in b["bauds"]] if b.get("bauds") else None,
                                max_id=int(b.get("max_id", 30))),
    "set_id": lambda r, b: r.set_id(b["old"], b["new"]),
    "set_baud": lambda r, b: r.set_baud(b["baud"], b.get("ids")),
    "assign_motor": lambda r, b: r.assign_motor(b["joint"], b["protocol"], b["baud"], b["old_id"]),
    "led": lambda r, b: r.led(b["id"], _f(b, "seconds", 3.0)),
    "reboot": lambda r, b: r.reboot(b["id"]),
    "setup_motors": lambda r, b: r.setup_motors(b.get("ids"), multi_turn=bool(b.get("multi_turn", True)),
                                                return_delay_us=int(b.get("return_delay_us", 0))),
    "motor_info": lambda r, b: r.motor_info(b["id"]),
    "settings": lambda r, b: r.update_settings(b),
    "sim_hand_pose": lambda r, b: r.sim_hand_pose(b.get("pose", "zero")),
    "sim_hand_move": lambda r, b: r.sim_hand_move(b["joint"], _f(b, "deg", 10.0)),
}


def make_handler(robot: Robot, stop_event: threading.Event):
    urdf_dir = robot.cfg.urdf_path.parent.resolve()

    class Handler(BaseHTTPRequestHandler):
        server_version = "RumiDashboard/1.0"
        protocol_version = "HTTP/1.1"

        def log_message(self, fmt, *args):  # keep the console for the robot log
            pass

        def _send(self, code, body, ctype, cache=False):
            self.send_response(code)
            self.send_header("Content-Type", ctype)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "max-age=3600" if cache else "no-store")
            self.end_headers()
            self.wfile.write(body)

        def _json(self, obj, code=200):
            self._send(code, json.dumps(obj, default=_json_default).encode("utf-8"), MIME[".json"])

        def _file(self, base: Path, rel: str):
            try:
                path = (base / unquote(rel)).resolve()
                path.relative_to(base.resolve())          # no escaping the folder
            except (ValueError, OSError):
                return self._send(403, b"forbidden", "text/plain")
            if not path.is_file():
                return self._send(404, b"not found", "text/plain")
            self._send(200, path.read_bytes(), MIME.get(path.suffix.lower(), "application/octet-stream"),
                       cache=path.suffix.lower() in (".stl", ".obj"))

        def _three(self, rel):
            local = WEB_DIR / "vendor" / "three"
            if (local / unquote(rel)).is_file():          # offline copy (see README)
                return self._file(local, rel)
            if not re.fullmatch(r"[\w\-][\w.\-]*(/[\w\-][\w.\-]*)*\.js", rel, re.ASCII):   # no "..", no odd chars
                return self._send(404, b"not found", "text/plain")
            self.send_response(302)
            self.send_header("Location", THREE_CDN + rel)
            self.send_header("Content-Length", "0")
            self.end_headers()

        def do_GET(self):
            path = urlparse(self.path).path
            try:
                if path in ("/", "/index.html"):
                    return self._file(WEB_DIR, "index.html")
                if path.startswith("/web/"):
                    return self._file(WEB_DIR, path[len("/web/"):])
                if path.startswith("/urdf/"):
                    return self._file(urdf_dir, path[len("/urdf/"):])
                if path.startswith("/vendor/three/"):
                    return self._three(path[len("/vendor/three/"):])
                if path == "/api/info":
                    return self._json(robot.describe())
                if path == "/api/state":
                    return self._json(robot.snapshot())
                if path == "/api/ports":
                    return self._json({"ports": list_ports()})
                if path == "/api/stream":
                    return self._stream()
                return self._send(404, b"not found", "text/plain")
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
                pass

        def _stream(self):
            self.send_response(200)
            self.send_header("Content-Type", "text/event-stream")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Connection", "keep-alive")
            self.end_headers()
            self.close_connection = True
            try:
                while not stop_event.is_set():
                    data = json.dumps(robot.snapshot(), default=_json_default)
                    self.wfile.write(f"data: {data}\n\n".encode("utf-8"))
                    self.wfile.flush()
                    time.sleep(0.1)
            except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError, OSError):
                pass

        def do_POST(self):
            path = urlparse(self.path).path
            if not path.startswith("/api/"):
                return self._send(404, b"not found", "text/plain")
            if self.headers.get("X-Rumi") != "1":
                return self._json({"ok": False, "error": "missing X-Rumi header"}, 403)
            try:
                length = int(self.headers.get("Content-Length") or 0)
                body = json.loads(self.rfile.read(length) or b"{}") if length else {}
            except (ValueError, json.JSONDecodeError):
                return self._json({"ok": False, "error": "invalid JSON"}, 400)
            cmd = COMMANDS.get(path[len("/api/"):])
            if cmd is None:
                return self._json({"ok": False, "error": f"unknown command {path}"}, 404)
            try:
                result = cmd(robot, body)
                return self._json({"ok": True, "result": result})
            except (RobotError, DxlError, ValueError, KeyError) as e:
                msg = f"missing field {e}" if isinstance(e, KeyError) else str(e)
                return self._json({"ok": False, "error": msg})
            except Exception as e:
                traceback.print_exc()
                return self._json({"ok": False, "error": f"internal error: {type(e).__name__}: {e}"})

    return Handler


def _json_default(o):
    if isinstance(o, (set, tuple)):
        return list(o)
    if isinstance(o, Path):
        return str(o)
    return str(o)


def serve(robot: Robot, host="127.0.0.1", port=8000, open_browser=False):
    stop = threading.Event()
    httpd = ThreadingHTTPServer((host, port), make_handler(robot, stop))
    httpd.daemon_threads = True
    url = f"http://{'127.0.0.1' if host in ('0.0.0.0', '') else host}:{port}"
    print(f"Rumi dashboard on {url}   (Ctrl+C to quit)", flush=True)
    if host not in ("127.0.0.1", "localhost"):
        print("WARNING: the dashboard is reachable from the network and has no password: anyone who can open it "
              "can move the robot.", flush=True)
    if open_browser:
        threading.Timer(0.8, lambda: webbrowser.open(url)).start()
    try:
        httpd.serve_forever(poll_interval=0.25)
    except KeyboardInterrupt:
        pass
    finally:
        stop.set()
        httpd.server_close()
        powered = list(robot.q_cmd)
        robot.disconnect()
        if powered:
            print(f"Note: {len(powered)} motor(s) still have torque on and hold their last position.", flush=True)
