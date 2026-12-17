"""Tests for rumi_control. No hardware needed: they run on the simulated Dynamixel bus.

    cd Dog
    python -m unittest discover -s tests -v

Every test works on a temporary copy of URDF/joint_mapping.json: the real file is never written.
"""
import json
import math
import random
import shutil
import sys
import tempfile
import threading
import time
import unittest
import urllib.error
import urllib.request
from http.server import ThreadingHTTPServer
from pathlib import Path
from unittest import mock

sys.path.insert(0, str(Path(__file__).resolve().parent.parent))

from rumi_control.config import DEFAULT_CALIB, DEFAULT_IDS, ConfigError, RobotConfig, load_motor_ids  # noqa: E402
from rumi_control.dxl import P2  # noqa: E402
from rumi_control.kinematics import JOINT_ORDER, LEGS  # noqa: E402
from rumi_control.robot import Robot, RobotError, wrap_counts  # noqa: E402
from rumi_control.server import make_handler  # noqa: E402
from rumi_control.sim import crc16  # noqa: E402

D = math.degrees
EXPECTED_IDS = {"FL": (4, 5, 6), "FR": (3, 2, 1), "BL": (10, 11, 12), "BR": (7, 8, 9)}   # assign_motor.yaml


def wait_for(cond, timeout=3.0, step=0.02):
    end = time.monotonic() + timeout
    while time.monotonic() < end:
        if cond():
            return True
        time.sleep(step)
    return bool(cond())


def max_error_deg(robot, goal):
    return max(D(abs(robot.joints[n].q - v)) for n, v in goal.items())


class SimCase(unittest.TestCase):
    """A temporary calibration file and simulated robots that are disconnected after each test."""

    def setUp(self):
        self.tmp = Path(tempfile.mkdtemp(prefix="rumi_test_"))
        self.calib = self.tmp / "joint_mapping.json"
        shutil.copy(DEFAULT_CALIB, self.calib)
        self.cfg = RobotConfig.load(calib=self.calib)
        self.robots = []

    def tearDown(self):
        for r in self.robots:
            r.disconnect()
        shutil.rmtree(self.tmp, ignore_errors=True)

    def robot(self, protocol=2, baud=1_000_000, mode="single", echo=False, autodetect=False, gravity=False):
        r = Robot(self.cfg)
        self.robots.append(r)
        opts = {"protocol": protocol, "baud": baud, "mode": mode, "echo": echo, "gravity": gravity}
        if autodetect:
            r.connect(sim=True, sim_options=opts)
        else:
            r.connect(sim=True, protocol=protocol, baud=baud, sim_options=opts, echo=echo)
        self.assertTrue(wait_for(lambda: r.hz > 0, 3.0), "control loop does not run")
        return r


# ----------------------------------------------------------------------------- files
class ConfigTests(unittest.TestCase):
    def expected(self):
        return {f"{leg}_{p}_joint": i for leg, ids in EXPECTED_IDS.items() for p, i in zip(("hip", "thigh", "calf"), ids)}

    def test_motor_ids_from_yaml(self):
        self.assertEqual(load_motor_ids(DEFAULT_IDS), self.expected())

    def test_motor_ids_without_pyyaml(self):
        with mock.patch.dict(sys.modules, {"yaml": None}):          # import yaml -> ImportError
            self.assertEqual(load_motor_ids(DEFAULT_IDS), self.expected())

    def test_duplicate_and_missing_ids_rejected(self):
        with tempfile.TemporaryDirectory() as d:
            p = Path(d) / "ids.yaml"
            p.write_text('{"motor": [{"name": "right_front", "hip": 3, "thigh": 3, "calf": 1}]}', encoding="utf-8")
            with self.assertRaises(ConfigError):
                load_motor_ids(p)
            text = DEFAULT_IDS.read_text(encoding="utf-8").replace('"calf": 12', '"calf": 1')
            p.write_text(text, encoding="utf-8")
            if text != DEFAULT_IDS.read_text(encoding="utf-8"):
                with self.assertRaisesRegex(ConfigError, "used by both"):
                    load_motor_ids(p)

    def test_calibration_matches_ids(self):
        cfg = RobotConfig.load()
        self.assertEqual(cfg.warnings, [])
        for n in JOINT_ORDER:
            self.assertEqual(cfg.cal[n].dxl_id, cfg.ids[n])
            self.assertTrue(cfg.cal[n].calibrated)
            self.assertIn(cfg.cal[n].direction, (1, -1))


# ----------------------------------------------------------------------------- kinematics
class KinematicsTests(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.robot = Robot(RobotConfig.load())
        cls.kin = cls.robot.kin

    def test_urdf(self):
        model = self.robot.cfg.urdf
        self.assertEqual(len(model.links), 13)
        self.assertEqual(len([j for j in model.joints.values() if j.type == "revolute"]), 12)
        self.assertAlmostEqual(model.total_mass, 2.673, places=2)

    def test_named_poses_within_limits(self):
        for name in ("zero", "stand", "crouch", "tall", "sit", "wide", "rest"):
            self.assertIn(name, self.kin.poses)
            for n, v in self.kin.poses[name].items():
                j = self.robot.joints[n]
                self.assertTrue(j.lower - 1e-9 <= v <= j.upper + 1e-9, f"{name}: {n} = {D(v):.1f} deg")

    def test_stand_is_level_and_mirrored(self):
        feet = self.kin.stand_feet
        zs = [f[2] for f in feet.values()]
        self.assertLess(max(zs) - min(zs), 1e-6)
        q = self.kin.stand_q
        for part in ("thigh", "calf"):
            self.assertAlmostEqual(q[f"FL_{part}_joint"], -q[f"FR_{part}_joint"])
            self.assertAlmostEqual(q[f"BL_{part}_joint"], -q[f"BR_{part}_joint"])
        self.assertGreater(self.kin.stand_height, 0.15)

    def test_ik_round_trip(self):
        rng = random.Random(3)
        for leg in LEGS:
            L = self.kin.legs[leg]
            for _ in range(40):
                q = [rng.uniform(lo + 0.05, hi - 0.05) for lo, hi in zip(L.lower, L.upper)]
                _, err = L.ik(L.foot(q), self.kin.leg_q(self.kin.stand_q, leg))
                self.assertLess(err, 2e-4, f"{leg} {q}")

    def test_body_pose_keeps_feet(self):
        q, err = self.kin.body_pose(z=-0.03, pitch=math.radians(5))
        self.assertLess(err, 1e-3)
        _, err = self.kin.body_pose(z=0.4)
        self.assertGreater(err, 0.05)              # out of reach is reported, not hidden

    def test_static_load_of_the_original_stand(self):
        # why the back calves overloaded: the centre of mass is ~5 cm behind the middle of the feet
        s = self.kin.static_load(self.kin.original_stand_q)
        self.assertAlmostEqual(sum(s["force"].values()), self.robot.cfg.urdf.total_mass * 9.81, places=6)
        self.assertLess(s["com_offset"][0], -0.04)
        t = {n: abs(v) for n, v in s["torque"].items()}
        self.assertGreater(t["BL_calf_joint"], 1.9 * t["FL_calf_joint"])
        self.assertGreater(t["BR_calf_joint"], 1.9 * t["FR_calf_joint"])
        self.assertGreater(s["margin"], 0.05)      # stable, just badly shared

    def test_balanced_stand_shares_the_load(self):
        kin = self.kin
        s = kin.static_load(kin.stand_q)
        self.assertLess(abs(s["com_offset"][0]), 0.001)
        calves = [abs(s["torque"][f"{leg}_calf_joint"]) for leg in LEGS]
        self.assertLess(max(calves) / min(calves), 1.1)
        original = kin.static_load(kin.original_stand_q)["torque"]
        self.assertLess(max(abs(v) for v in s["torque"].values()), 0.65 * abs(original["BL_calf_joint"]))
        self.assertAlmostEqual(kin.stand_height, -sum(f[2] for f in kin.stand_feet.values()) / 4 + 0.02, places=4)
        self.assertLess(kin.balance_shift, 0)      # the feet moved back, under the centre of mass

    def test_rest_pose_and_lie_down_path(self):
        kin = self.kin
        self.assertGreaterEqual(kin.rest_drop, 0.10)
        path = kin.rest_path
        self.assertIs(path[0], kin.stand_q)
        self.assertEqual(path[-1], kin.poses["rest"])
        start = kin.feet(path[0])
        for q in path:
            feet = kin.feet(q)
            for leg in LEGS:                       # the feet stay where they stand: no sliding
                self.assertLess(abs(feet[leg][0] - start[leg][0]), 1e-3)
                self.assertLess(abs(feet[leg][1] - start[leg][1]), 1e-3)
            self.assertLess(max(abs(v) for v in kin.static_load(q)["torque"].values()), 0.95)
            self.assertTrue(kin.within_limits(q))
        floor = min(f[2] for f in kin.feet(path[-1]).values()) - 0.02
        for leg in LEGS:                           # knees well clear of the floor
            self.assertGreater(kin.legs[leg].knee(kin.leg_q(path[-1], leg))[2] - floor, 0.05)


# ----------------------------------------------------------------------------- units and packets
class UnitTests(unittest.TestCase):
    def test_protocol2_crc(self):
        # Ping to ID 1, example from the ROBOTIS Protocol 2.0 manual: FF FF FD 00 01 03 00 01 19 4E
        self.assertEqual(crc16(bytes([0xFF, 0xFF, 0xFD, 0x00, 0x01, 0x03, 0x00, 0x01])), 0x4E19)

    def test_wrap_counts(self):
        self.assertEqual(wrap_counts(4095), -1)
        self.assertEqual(wrap_counts(-4095), 1)
        self.assertEqual(wrap_counts(2047), 2047)
        self.assertEqual(wrap_counts(2048), -2048)

    def test_joint_angle_mapping(self):
        robot = Robot(RobotConfig.load())
        for n, j in robot.joints.items():
            zero = j.cal.zero_raw
            self.assertAlmostEqual(j.q_of(round(zero)), 0.0, delta=0.002, msg=n)
            for q in (j.lower, 0.0, j.upper):
                raw = j.raw_of(q, round(zero))
                self.assertAlmostEqual(j.q_of(raw), q, delta=0.002, msg=n)
            # the motor counts up for + when direction is +1
            self.assertEqual(j.raw_of(0.1, round(zero)) > j.raw_of(0.0, round(zero)), j.cal.direction > 0)

    def test_wrap_limits_found_in_real_calibration(self):
        robot = Robot(RobotConfig.load())
        for j in robot.joints.values():
            j.info = {"turn_mode": "single", "limits": (0, 4095)}         # factory position limits
        limited = sorted(n for n, j in robot.joints.items() if j.wrap_warning())
        self.assertEqual(limited, ["BL_hip_joint", "BR_thigh_joint", "FL_thigh_joint", "FR_thigh_joint"])


# ----------------------------------------------------------------------------- robot on the simulated bus
class RobotTests(SimCase):
    def test_autodetect_protocol1_with_echo(self):
        r = self.robot(protocol=1, baud=57600, echo=True, autodetect=True)
        self.assertEqual((r.conn["protocol"], r.conn["baud"], r.conn["echo"]), (1, 57600, True))
        self.assertTrue(all(j.online for j in r.joints.values()))
        self.assertEqual({j.model for j in r.joints.values()}, {310})

    def test_wrap_protection_then_setup(self):
        r = self.robot(mode="single")
        r.sim_hand_pose({n: 0.0 for n in JOINT_ORDER})
        r.sim_hand_move("BL_hip_joint", -2.0)            # 2 deg past the motor's 0/360 point
        time.sleep(0.1)
        with self.assertRaisesRegex(RobotError, "0/360"):
            r.torque_on()
        self.assertFalse(any(m.torque for m in r.sim.motors))
        r.setup_motors(multi_turn=True, return_delay_us=0)
        self.assertTrue(all(j.wrap_warning() is None for j in r.joints.values()))
        r.torque_on()
        r.go_to_pose("stand", 0.8)
        self.assertTrue(wait_for(lambda: max_error_deg(r, r.kin.poses["stand"]) < 0.5, 3.0))
        for n in JOINT_ORDER:                             # what the simulated robot really did
            self.assertAlmostEqual(r.sim.joint_angle(n), r.kin.poses["stand"][n], delta=math.radians(0.5))

    def test_out_of_range_reading_refuses_torque(self):
        r = self.robot(mode="multi")
        r.sim_hand_move("FL_calf_joint", 25)              # URDF range is [-86.5, +5.7]
        time.sleep(0.1)
        with self.assertRaisesRegex(RobotError, "check its calibration"):
            r.torque_on()

    def test_targets_are_clamped_and_estop(self):
        r = self.robot(mode="multi")
        r.torque_on()
        r.set_targets({"FL_hip_joint": math.radians(200)})
        self.assertTrue(wait_for(lambda: abs(r.joints["FL_hip_joint"].q - r.joints["FL_hip_joint"].upper) < 0.01, 4.0))
        r.estop()
        self.assertFalse(any(m.torque for m in r.sim.motors))
        self.assertEqual(r.q_cmd, {})

    def test_gait(self):
        r = self.robot(mode="multi")
        r.torque_on()
        r.go_to_pose("stand", 0.6)
        self.assertTrue(wait_for(lambda: r.motion is None, 3.0))
        r.gait_start(vx=0.08, period=0.5, step_height=0.03)
        start = r.sim.joint_angle("FL_thigh_joint")
        self.assertTrue(wait_for(lambda: abs(r.sim.joint_angle("FL_thigh_joint") - start) > math.radians(3), 3.0))
        with self.assertRaises(RobotError):
            r.set_targets({"FL_hip_joint": 0.1})
        r.gait_stop()
        self.assertTrue(wait_for(lambda: r.motion is None, 4.0))
        self.assertLess(max_error_deg(r, r.kin.poses["stand"]), 1.0)

    def test_missing_motor_and_hardware_error(self):
        r = self.robot(mode="multi")
        m9 = next(m for m in r.sim.motors if m.id == 9)
        with r.sim.lock:
            r.sim.motors.remove(m9)
        self.assertTrue(wait_for(lambda: not r.joints["BR_calf_joint"].online, 3.0))
        self.assertTrue(all(j.online for n, j in r.joints.items() if n != "BR_calf_joint"))
        with self.assertRaises(RobotError):
            r.torque_on()
        with r.sim.lock:
            r.sim.motors.append(m9)
        self.assertTrue(wait_for(lambda: r.joints["BR_calf_joint"].online, 4.0))
        r.torque_on()
        r.sim.inject_fault(5, 32)                         # overload on FL_thigh
        self.assertTrue(wait_for(lambda: not r.joints["FL_thigh_joint"].torque, 3.0))
        self.assertTrue(wait_for(lambda: r.snapshot()["joints"][1]["errors"], 2.0))
        r.torque_off()
        r.reboot(5)
        self.assertTrue(wait_for(lambda: not r.snapshot()["joints"][1]["errors"], 2.0))

    def stand_up(self, r):
        r.torque_on()
        r.go_to_pose("stand", 0.6)
        self.assertTrue(wait_for(lambda: r.motion is None, 3.0))

    def log_text(self, r):
        return "\n".join(e["msg"] for e in r.log)

    def test_weight_is_shared_in_the_balanced_stand(self):
        r = self.robot(mode="multi", gravity=True)            # the simulated motors carry the robot's weight
        self.stand_up(r)
        time.sleep(0.4)
        load = {leg: r.joints[f"{leg}_calf_joint"].effort for leg in LEGS}
        self.assertLess(max(load.values()) / min(load.values()), 1.3, load)
        self.assertIn("peak load", r.last_report["text"])
        r.go_to(r.kin.original_stand_q, 0.6, "original stand")
        self.assertTrue(wait_for(lambda: r.motion is None, 3.0))
        time.sleep(0.4)
        load = {leg: r.joints[f"{leg}_calf_joint"].effort for leg in LEGS}
        self.assertGreater(load["BL"], 1.8 * load["FL"], load)
        self.assertGreater(load["BR"], 1.8 * load["FR"], load)

    def test_overload_protection_lies_down_before_the_motor_trips(self):
        r = self.robot(mode="multi")
        self.stand_up(r)
        r.sim.push("BL_calf_joint", 5.7)                      # ~95 % of what the motor can hold
        self.assertTrue(wait_for(lambda: r.motion is not None and r.motion.name == "lie down", 2.0))
        r.sim.push("BL_calf_joint", 0.0)
        self.assertTrue(wait_for(lambda: not r.q_cmd, 6.0))  # lay down, then torque off
        self.assertFalse(any(m.torque for m in r.sim.motors))
        self.assertEqual([j.name for j in r.joints.values() if j.error], [])   # the motor never tripped
        self.assertIn("overload protection", self.log_text(r))
        for n, v in r.kin.poses["rest"].items():
            self.assertAlmostEqual(r.sim.joint_angle(n), v, delta=math.radians(2), msg=n)

    def test_motor_trip_lie_down_then_clear_errors(self):
        r = self.robot(mode="multi")
        self.stand_up(r)
        r.sim.inject_fault(12, 32)                            # BL_calf trips with an overload error
        self.assertTrue(wait_for(lambda: r.motion is not None and r.motion.name == "lie down", 2.0))
        self.assertTrue(wait_for(lambda: not r.q_cmd, 6.0))
        self.assertIn("BL_calf_joint (ID 12) lost torque: overload. Lying down", self.log_text(r))
        self.assertEqual(self.log_text(r).count("overload"), 1)   # one event, reported once
        self.assertTrue(r.snapshot()["joints"][8]["alarm"])
        with self.assertRaisesRegex(RobotError, "Clear errors"):
            r.torque_on()
        self.assertEqual(r.clear_errors(), ["BL_calf_joint"])
        self.assertTrue(wait_for(lambda: not r.snapshot()["joints"][8]["alarm"], 2.0))
        r.torque_on()
        self.assertEqual(len(r.q_cmd), 12)

    def test_protocol1_alarm_shutdown_and_clear(self):
        r = self.robot(protocol=1, mode="multi")
        self.stand_up(r)
        r.sim.inject_fault(12, 32)                            # Protocol 1.0: Torque Limit drops to 0
        self.assertTrue(wait_for(lambda: not r.q_cmd, 6.0))
        self.assertEqual(r.joints["BL_calf_joint"].torque_limit, 0)
        self.assertIn("lost torque", self.log_text(r))
        self.assertEqual(r.clear_errors(), ["BL_calf_joint"])
        self.assertTrue(wait_for(lambda: r.joints["BL_calf_joint"].torque_limit == 1023, 2.0))
        r.torque_on()
        self.assertTrue(wait_for(lambda: all(j.torque for j in r.joints.values()), 2.0))

    def test_fault_handled_once_then_controls_work(self):
        r = self.robot(mode="multi")
        r.update_settings({"fault_action": "hold"})
        self.stand_up(r)
        r.sim.inject_fault(12, 32)
        self.assertTrue(wait_for(lambda: "BL_calf_joint" not in r.q_cmd, 2.0))
        self.assertTrue(wait_for(lambda: "holding position" in self.log_text(r), 2.0))
        self.assertEqual(len(r.q_cmd), 11)                    # the others hold
        r.go_to_pose("crouch", 0.5)                           # still allowed while the error stays
        self.assertTrue(wait_for(lambda: r.motion is None, 3.0))
        crouch = {n: v for n, v in r.kin.poses["crouch"].items() if n != "BL_calf_joint"}
        self.assertLess(max_error_deg(r, crouch), 0.5)

    def test_low_supply_is_one_fault(self):
        r = self.robot(mode="multi")
        self.stand_up(r)
        r.sim.set_supply(9.2)                                 # the battery sags below volt_stop (9.8 V)
        self.assertTrue(wait_for(lambda: not r.q_cmd, 6.0))  # lay down, then torque off
        faults = [e["msg"] for e in r.log if e["level"] == "error"]
        self.assertEqual(len(faults), 1, faults)
        self.assertRegex(faults[0], r"supply 9\.\d V at \w+ \(ID \d+\) and 11 more\. Lying down")
        with self.assertRaisesRegex(RobotError, "charge the battery"):
            r.torque_on()
        r.sim.set_supply(12.0)
        self.assertTrue(wait_for(lambda: not r.snapshot()["alerts"], 2.0))
        r.torque_on()

    def test_settings_are_validated(self):
        r = Robot(self.cfg)
        self.assertEqual(r.update_settings({"fault_action": "release", "effort_stop": "85"})["effort_stop"], 85.0)
        for bad in ({"fault_action": "panic"}, {"effort_stop": 500}, {"effort_time": "soon"}, {"nope": 1}):
            with self.assertRaises(RobotError):
                r.update_settings(bad)

    def test_calibration_capture_direction_and_save(self):
        real_before = DEFAULT_CALIB.read_bytes()
        r = self.robot(mode="multi")
        r.sim_hand_pose("zero")
        time.sleep(0.1)
        changes = r.calib_capture()
        self.assertEqual(len(changes), 12)
        for c in changes:
            self.assertLess(abs((c["new"] - c["old"] + 180) % 360 - 180), 0.1, c)
        r.calib_set("FR_thigh_joint", direction=-1)       # wrong on purpose (the robot's is +1)
        r.calib_direction_test("FR_thigh_joint")
        r.sim_hand_move("FR_thigh_joint", 10)
        self.assertTrue(wait_for(lambda: r.dir_test["result"] is not None, 2.0))
        self.assertEqual((r.dir_test["result"], r.dir_test["changed"]), (1, True))
        backup = r.calib_save()
        saved = json.loads(self.calib.read_text(encoding="utf-8"))
        self.assertEqual(saved["FR_thigh_joint"]["direction"], 1)
        self.assertTrue(backup and Path(backup).parent == self.tmp / "calib_backups")
        self.assertEqual(DEFAULT_CALIB.read_bytes(), real_before)

    def test_ids_scan_and_assign_new_motor(self):
        r = self.robot(mode="multi")
        with self.assertRaisesRegex(RobotError, "already used"):
            r.set_id(5, 6)
        r.set_id(12, 40)
        self.assertFalse(r.joints["BL_calf_joint"].online)
        found = r.scan(protocols=(2,), bauds=[1_000_000], max_id=60)
        self.assertEqual(sorted(x["id"] for x in found), [1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 40])
        r.set_id(40, 12)
        self.assertTrue(r.joints["BL_calf_joint"].online)
        # a replacement motor straight from the box: ID 1, 57600 bps (and the real ID 1 unplugged)
        m12 = next(m for m in r.sim.motors if m.id == 12)
        m1 = next(m for m in r.sim.motors if m.id == 1)
        with r.sim.lock:
            r.sim.motors.remove(m1)
            m12.mem[P2.ID.addr] = 1
            m12.mem[P2.BAUD_RATE.addr] = P2.BAUD_CODES[57600]
        self.assertTrue(wait_for(lambda: not r.joints["BL_calf_joint"].online, 3.0))
        found = r.scan(protocols=(2,), bauds=[57600], max_id=252)
        self.assertEqual([(x["id"], x["baud"]) for x in found], [(1, 57600)])
        r.assign_motor("BL_calf_joint", 2, 57600, 1)
        self.assertEqual((m12.id, m12.baud), (12, 1_000_000))
        self.assertTrue(r.joints["BL_calf_joint"].online)
        with self.assertRaisesRegex(RobotError, "Protocol"):
            r.assign_motor("BL_calf_joint", 1, 57600, 1)

    def test_connect_without_known_motor_then_scan(self):
        from rumi_control import sim

        def lone_motor(cfg, **kw):
            return sim.SimWorld([sim.SimMotor(37, protocol=2, baud=115200)])  # unknown ID and baud rate

        r = Robot(self.cfg)
        self.robots.append(r)
        with mock.patch.object(sim, "build_sim_world", lone_motor):
            with self.assertRaisesRegex(RobotError, "No motor answered"):
                r.connect(sim=True, protocol=2)                       # command line default: needs a motor
            conn = r.connect(sim=True, protocol=2, require_motor=False)   # dashboard / scan: port stays open
        self.assertEqual((conn["motors_found"], conn["protocol"], conn["baud"]), (0, 2, 57600))
        found = r.scan(protocols=(2,), bauds=[57600, 115200], max_id=252)
        self.assertEqual([(x["id"], x["baud"], x["joint"]) for x in found], [(37, 115200, None)])

    def test_baud_change_round_trip(self):
        r = self.robot(mode="multi")
        res = r.set_baud(57600)
        self.assertEqual((len(res["ok"]), res["missing"], r.bus.baudrate), (12, [], 57600))
        res = r.set_baud(1_000_000)
        self.assertEqual((len(res["ok"]), r.bus.baudrate), (12, 1_000_000))
        with self.assertRaises(RobotError):
            r.set_baud(12345)


# ----------------------------------------------------------------------------- web dashboard
class ServerTests(SimCase):
    def setUp(self):
        super().setUp()
        self.r = self.robot(mode="multi")
        self.stop = threading.Event()
        self.httpd = ThreadingHTTPServer(("127.0.0.1", 0), make_handler(self.r, self.stop))
        self.httpd.daemon_threads = True
        threading.Thread(target=self.httpd.serve_forever, daemon=True).start()
        self.base = f"http://127.0.0.1:{self.httpd.server_address[1]}"

    def tearDown(self):
        self.stop.set()
        self.httpd.shutdown()
        self.httpd.server_close()
        super().tearDown()

    def get(self, path):
        try:
            with urllib.request.urlopen(self.base + path, timeout=10) as res:
                return res.status, res.headers.get("Content-Type"), res.read()
        except urllib.error.HTTPError as e:
            with e:
                return e.code, e.headers.get("Content-Type"), e.read()

    def post(self, cmd, body=None, header=True):
        req = urllib.request.Request(self.base + "/api/" + cmd, data=json.dumps(body or {}).encode(), method="POST",
                                     headers={"Content-Type": "application/json", **({"X-Rumi": "1"} if header else {})})
        try:
            with urllib.request.urlopen(req, timeout=30) as res:
                return res.status, json.loads(res.read())
        except urllib.error.HTTPError as e:
            with e:
                return e.code, json.loads(e.read())

    def test_pages_and_files(self):
        self.assertEqual(self.get("/")[0], 200)
        status, ctype, _ = self.get("/web/app.js")
        self.assertEqual((status, ctype.split(";")[0]), (200, "text/javascript"))
        status, _, body = self.get("/urdf/rumi_printed.urdf")
        self.assertEqual(status, 200)
        self.assertIn(b"<robot", body)
        self.assertIn(self.get("/urdf/..%2f..%2frumi_control/robot.py")[0], (403, 404))
        self.assertIn(self.get("/web/..%5c..%5cassign_motor.yaml")[0], (403, 404))

    def test_three_js_local_copy_or_cdn(self):
        import http.client
        def raw_get(path):
            conn = http.client.HTTPConnection("127.0.0.1", self.httpd.server_address[1], timeout=10)
            conn.request("GET", path)
            res = conn.getresponse()
            out = res.status, res.getheader("Location"), res.read()
            conn.close()
            return out
        status, location, _ = raw_get("/vendor/three/build/three.module.js")      # no local copy: CDN
        self.assertEqual(status, 302)
        self.assertTrue(location.startswith("https://cdn.jsdelivr.net/npm/three@"))
        self.assertEqual(raw_get("/vendor/three/../server.py")[0], 404)
        web = self.tmp / "web"
        (web / "vendor" / "three" / "build").mkdir(parents=True)
        (web / "vendor" / "three" / "build" / "three.module.js").write_text("export const LOCAL = 1;")
        with mock.patch("rumi_control.server.WEB_DIR", web):                      # offline copy is preferred
            status, _, body = raw_get("/vendor/three/build/three.module.js")
        self.assertEqual((status, body), (200, b"export const LOCAL = 1;"))

    def test_info_state_and_stream(self):
        info = json.loads(self.get("/api/info")[2])
        self.assertEqual([j["id"] for j in info["joints"]], [i for leg in LEGS for i in EXPECTED_IDS[leg]])
        state = json.loads(self.get("/api/state")[2])
        self.assertTrue(state["connection"]["connected"])
        with urllib.request.urlopen(self.base + "/api/stream", timeout=10) as res:
            line = res.readline().decode()
        self.assertTrue(line.startswith("data: "))
        self.assertEqual(len(json.loads(line[6:])["joints"]), 12)

    def test_commands(self):
        self.assertEqual(self.post("estop", header=False)[0], 403)          # foreign pages cannot send commands
        self.assertEqual(self.post("nope")[0], 404)
        self.assertEqual(self.post("torque", {"on": True}), (200, {"ok": True, "result": None}))
        self.assertTrue(all(m.torque for m in self.r.sim.motors))
        status, res = self.post("pose", {"name": "flying"})
        self.assertFalse(res["ok"])
        self.assertIn("unknown pose", res["error"])
        self.assertTrue(self.post("pose", {"name": "stand", "duration": 0.5})[1]["ok"])
        self.assertTrue(self.post("estop")[1]["ok"])
        self.assertFalse(any(m.torque for m in self.r.sim.motors))
        status, res = self.post("lie_down")
        self.assertIn("Torque is off", res["error"])
        self.assertEqual(self.post("clear_errors"), (200, {"ok": True, "result": []}))
        status, res = self.post("settings", {"fault_action": "hold", "effort_stop": "80"})
        self.assertEqual((res["result"]["fault_action"], res["result"]["effort_stop"]), ("hold", 80.0))
        self.assertIn("fault_action", self.post("settings", {"fault_action": "x"})[1]["error"])

    def test_lie_down_command(self):
        self.post("torque", {"on": True})
        self.assertTrue(self.post("pose", {"name": "stand", "duration": 0.5})[1]["ok"])
        self.assertTrue(wait_for(lambda: self.r.motion is None, 3.0))
        self.assertTrue(self.post("lie_down")[1]["ok"])
        self.assertIn("lying down", self.post("pose", {"name": "stand"})[1]["error"])   # no interrupting it
        self.assertTrue(wait_for(lambda: not self.r.q_cmd, 6.0))
        self.assertFalse(any(m.torque for m in self.r.sim.motors))
        info = json.loads(self.get("/api/info")[2])
        self.assertEqual(info["loads"][0]["pose"], "stand (original)")


if __name__ == "__main__":
    unittest.main()
