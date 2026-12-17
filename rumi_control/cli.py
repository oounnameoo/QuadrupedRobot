"""Command line for Rumi.  python -m rumi_control <command> --help  for details.

    ports                     list serial ports / USB-RS485 adapters
    urdf                      kinematic tree, joints, limits, motor IDs, masses (no hardware needed)
    ids [--check]             motor ID map from assign_motor.yaml (--check: ping them)
    scan                      search all baud rates / protocols for motors
    status [--watch]          live motor table
    torque on|off [JOINTS]    JOINTS: names (FL_hip_joint), legs (FL) or nothing for all
    pose NAME [--time S]      zero, stand, crouch, tall, sit, wide, rest (turns torque on if needed)
    move JOINT DEG [--time S] move one joint (URDF degrees)
    lie-down                  lower the body to 'rest' (feet in place), then torque off
    clear-errors              reboot motors with a hardware error (overload...) / restore their torque
    calibrate [--joints ..] [--direction]   interactive zero / direction calibration
    setup [--single-turn]     EEPROM setup: extended position mode, return delay 0
    set-id OLD NEW | set-baud BAUD | led ID | reboot ID
    dashboard [--open]        web dashboard (URDF view, status, calibration, IDs, control)

Common options: --port COM5 --baud 1000000 --protocol 2 (auto-detected when left out), --sim
"""
from __future__ import annotations

import argparse
import math
import os
import sys
import time

from .config import JOINT_ORDER, RobotConfig
from .dxl import list_ports, model_name
from .kinematics import LEG_TITLES, LEGS, PARTS
from .robot import Robot, RobotError

DEG = 180.0 / math.pi


def _fmt(v, spec, none="-"):
    return none if v is None else format(v, spec)


def _key_pressed():
    """True if Enter (or q) was pressed, without blocking."""
    if os.name == "nt":
        import msvcrt
        while msvcrt.kbhit():
            ch = msvcrt.getwch()
            if ch in ("\r", "\n", "q", "Q"):
                return ch
        return None
    import select
    if select.select([sys.stdin], [], [], 0)[0]:
        line = sys.stdin.readline()
        return "q" if line.strip().lower() == "q" else "\r"
    return None


def _live(render, period=0.3, until=None):
    """Redraw render() until Enter/q is pressed or until() is true. Returns the key or None."""
    if os.name == "nt":
        os.system("")  # enables ANSI escape codes in the Windows console
    lines = 0
    try:
        while True:
            text = render()
            if lines:
                sys.stdout.write(f"\x1b[{lines}F\x1b[J")
            sys.stdout.write(text + "\n")
            sys.stdout.flush()
            lines = text.count("\n") + 1
            key = _key_pressed()
            if key or (until and until()):
                return key
            time.sleep(period)
    except KeyboardInterrupt:
        return "q"


def status_table(robot: Robot, names=None):
    snap = robot.snapshot()
    rows = [f"{'joint':16} {'ID':>3} {'model':11} {'mode':10} {'torque':6} {'raw':>6} {'angle°':>8} "
            f"{'cmd°':>7} {'vel r/s':>7} {'A':>6} {'load%':>5} {'V':>5} {'°C':>4}  errors"]
    for j in snap["joints"]:
        if names and j["name"] not in names:
            continue
        if not j["online"]:
            rows.append(f"{j['name']:16} {j['id']:>3} {'-- not answering --':<40}")
            continue
        rows.append(
            f"{j['name']:16} {j['id']:>3} {j['model'] or '?':11} {(j['mode'] or '?')[:10]:10} "
            f"{'ON' if j['torque'] else 'off':6} {_fmt(j['raw'], '6d')} {_fmt(j['q'] and j['q'] * DEG, '+8.2f')} "
            f"{_fmt(j['cmd'] and j['cmd'] * DEG, '+7.1f')} {_fmt(j['dq'], '+7.2f')} {_fmt(j['current_a'], '+6.2f'):>6} "
            f"{_fmt(j['effort'], '5.0f'):>5} "
            f"{_fmt(j['voltage'], '5.1f')} {_fmt(j['temperature'], '4d')}  {', '.join(j['errors'])}")
    c = snap["connection"]
    head = (f"{c.get('port')}  {c.get('baud')} bps  Protocol {c.get('protocol')}.0  loop {snap['hz']:.0f} Hz"
            if c.get("connected") else "not connected")
    alerts = [f"  [{lvl}] {msg}" for lvl, msg in snap["alerts"]]
    return "\n".join([head] + rows + alerts)


def make_robot(args, connect=True, require_motor=True):
    cfg = RobotConfig.load(args.urdf, args.ids_file, args.calib)
    robot = Robot(cfg, echo_log=True)
    if connect:
        robot.connect(port=args.port, baud=args.baud, protocol=args.protocol, sim=args.sim,
                      sim_options={"protocol": args.sim_protocol, "baud": args.sim_baud, "mode": args.sim_mode},
                      require_motor=require_motor)
        time.sleep(0.3)
    return robot


def confirm(question, default=False):
    ans = input(f"{question} [{'Y/n' if default else 'y/N'}] ").strip().lower()
    return default if not ans else ans.startswith("y")


# ----------------------------------------------------------------------------- commands
def cmd_ports(args):
    ports = list_ports()
    if not ports:
        print("No serial ports found. Is the USB-RS485 adapter plugged in?")
    for p in ports:
        lat = f"  latency timer {p['latency_ms']} ms{' (set it to 1 ms!)' if (p['latency_ms'] or 0) > 2 else ''}" \
            if p["latency_ms"] is not None else ""
        print(f"{p['device']:14} {p['vid_pid']:10} {p['adapter'] or p['description']}{lat}")


def cmd_urdf(args):
    robot = make_robot(args, connect=False)
    info = robot.describe()
    print(f"Robot '{info['robot']}' from {info['urdf_file']}: {len(robot.cfg.urdf.links)} links, "
          f"{len(robot.cfg.urdf.joints)} joints, total mass {info['total_mass']:.3f} kg, "
          f"standing height {info['stand_height'] * 100:.1f} cm (hip axis above floor)\n")
    print("\n".join(info["tree"]))
    print(f"\n{'joint':16} {'ID':>3} {'axis':>12} {'lower°':>8} {'upper°':>8} {'effort':>6} {'vel':>5}  "
          f"{'zero°':>8} {'dir':>3}  + direction")
    for j in info["joints"]:
        c = robot.cfg.cal[j["name"]]
        axis = " ".join(f"{a:+.0f}" for a in j["axis"])
        print(f"{j['name']:16} {j['id']:>3} {axis:>12} {j['lower'] * DEG:+8.1f} {j['upper'] * DEG:+8.1f} "
              f"{j['effort'] or 0:6.1f} {j['velocity'] or 0:5.1f}  {c.zero_deg:8.2f} {c.direction:+3d}  "
              f"{j['positive']}{'' if c.calibrated else '  (not calibrated)'}")
    kin = robot.kin
    if kin.balance_shift is not None:
        print(f"\nBalanced stand: feet {abs(kin.balance_shift) * 1000:.0f} mm {'behind' if kin.balance_shift < 0 else 'in front of'}"
              f" the stand of control_rumi.py, so the centre of mass is over the middle of the feet. "
              f"'rest' is {kin.rest_drop * 100:.0f} cm lower on the same feet.")
    print(f"\nStatic load, standing on four feet (URDF masses; MX-64 stall torque about 6 N·m at 12 V):")
    print(f"{'pose':17} {'COM mm':>7} {'front calves N·m':>17} {'back calves N·m':>16} {'largest':>22}")
    for r in info["loads"]:
        t = r["torque"]
        print(f"{r['pose']:17} {r['com_offset_mm']:+7.0f} {abs(t['FL_calf_joint']):8.2f} {abs(t['FR_calf_joint']):8.2f} "
              f"{abs(t['BL_calf_joint']):7.2f} {abs(t['BR_calf_joint']):8.2f} "
              f"{r['max_joint'].replace('_joint', ''):>13} {r['max_torque']:.2f}")


def cmd_ids(args):
    robot = make_robot(args, connect=args.check)
    print(f"Motor IDs from {robot.cfg.ids_path.name}:\n")
    print(f"{'':22}" + "".join(f"{p:>8}" for p in PARTS))
    for leg in LEGS:
        cells = []
        for p in PARTS:
            j = robot.joints[f"{leg}_{p}_joint"]
            mark = "" if not args.check else (" ok" if j.online else " --")
            cells.append(f"{j.id}{mark}".rjust(8))
        print(f"{leg} ({LEG_TITLES[leg]})".ljust(22) + "".join(cells))
    if args.check:
        print()
        for j in robot.joints.values():
            print(f"  ID {j.id:>3} {j.name:16} " + (f"{model_name(j.model)} fw {j.firmware}, "
                                                     f"{j.info.get('operating_mode_name')} mode"
                                                     if j.online else "not answering"))
        robot.disconnect()


def cmd_scan(args):
    robot = make_robot(args, require_motor=False)      # the motors may all have unknown settings
    bauds = [int(b) for b in args.bauds.split(",")] if args.bauds else None
    protocols = tuple(int(p) for p in args.protocols.split(","))
    print(f"Scanning IDs 0..{args.max_id} (Protocol 2.0 uses a broadcast ping, so it finds all IDs) ...")
    found = robot.scan(protocols=protocols, bauds=bauds, max_id=args.max_id)
    for f in found:
        print(f"  Protocol {f['protocol']}.0 {f['baud']:>8} bps  ID {f['id']:>3}  {f['model_name']:11} fw {f['firmware']}"
              f"  {f['joint'] or '(not in assign_motor.yaml)'}")
    if not found:
        print("  nothing found: check 12 V power, the RS-485 wiring (D+ / D-) and the port")
    robot.disconnect()


def cmd_status(args):
    robot = make_robot(args)
    try:
        if args.watch:
            print("Live status, Enter or q to quit")
            _live(lambda: status_table(robot), period=0.5)
        else:
            print(status_table(robot))
    finally:
        robot.disconnect()


def cmd_torque(args):
    robot = make_robot(args)
    try:
        if args.state == "on":
            robot.torque_on(args.joints or None)
        else:
            if robot.q_cmd and not args.yes and not confirm("The robot will go limp. Is it supported?"):
                return
            robot.torque_off(args.joints or None)
        time.sleep(0.2)
        print(status_table(robot))
    finally:
        robot.disconnect()


def _move_and_wait(robot, fn, joints=None):
    names = robot._names(joints)
    missing = [n for n in names if n not in robot.q_cmd]
    if missing:
        robot.torque_on(missing)
    fn()
    while robot.motion is not None:
        time.sleep(0.05)
    time.sleep(0.3)
    print(status_table(robot, names))
    print("Torque stays ON (motors hold). Release with:  python -m rumi_control torque off")


def cmd_pose(args):
    robot = make_robot(args)
    try:
        if args.name not in robot.kin.poses:
            raise RobotError(f"unknown pose {args.name!r}; known: {', '.join(robot.kin.poses)}")
        _move_and_wait(robot, lambda: robot.go_to_pose(args.name, args.time))
    finally:
        robot.disconnect()


def cmd_move(args):
    robot = make_robot(args)
    try:
        name = robot._names(args.joint)[0]
        _move_and_wait(robot, lambda: robot.go_to({name: math.radians(args.deg)}, args.time, f"move {name}"), [name])
    finally:
        robot.disconnect()


def cmd_lie_down(args):
    robot = make_robot(args)
    try:
        if not robot.q_cmd:
            print("No joint has torque: the robot is not holding itself up. Nothing to do.")
            return
        robot.lie_down()
        end = time.monotonic() + 10
        while (robot.motion is not None or robot.q_cmd) and time.monotonic() < end:
            time.sleep(0.05)
        time.sleep(0.2)
        print(status_table(robot))
    finally:
        robot.disconnect()


def cmd_clear_errors(args):
    robot = make_robot(args)
    try:
        done = robot.clear_errors()
        time.sleep(0.3)
        print(f"Cleared: {', '.join(done)}" if done else "No motor reports an error.")
        print(status_table(robot))
    finally:
        robot.disconnect()


def cmd_calibrate(args):
    robot = make_robot(args)
    names = robot._names(args.joints or None)
    try:
        if any(robot.joints[n].torque for n in names):
            if not confirm("Torque is on: the robot will go limp. Is it supported?"):
                return
        robot.torque_off(names)
        print("\nZERO POSE (all joint angles 0 in the URDF): body level, each leg folded flat:\n"
              "  - hip roll 0: the leg plane is vertical (not tilted in or out)\n"
              "  - thigh pointing straight backwards (horizontal)\n"
              "  - calf folded forwards under the thigh, foot below the hip\n"
              "Put the robot in this pose by hand (the dashboard shows it as a ghost).\n"
              "The table updates live; with the current calibration a correct pose reads ~0°.\n"
              "Press Enter to capture, q to abort.\n")
        if robot.sim is not None:
            robot.sim_hand_pose("zero")
        key = _live(lambda: status_table(robot, names))
        if key in ("q", "Q"):
            print("aborted")
            return
        changes = robot.calib_capture(names)
        print(f"\n{'joint':16} {'old zero°':>9} {'new zero°':>9} {'change°':>8}")
        for c in changes:
            delta = (c["new"] - c["old"] + 180) % 360 - 180
            print(f"{c['joint']:16} {c['old']:9.2f} {c['new']:9.2f} {delta:+8.2f}")
        if args.direction:
            for n in names:
                robot.calib_direction_test(n)
                print(f"\n{n}: move it by hand in the + direction: {robot.dir_test['hint']}  (Enter to skip)")
                if robot.sim is not None:
                    robot.sim_hand_move(n, 12)
                _live(lambda: f"  waiting... {n} reads {_fmt(robot.joints[n].q and robot.joints[n].q * DEG, '+.1f')}°",
                      until=lambda: robot.dir_test is None or robot.dir_test["result"] is not None)
                t = robot.dir_test or {}
                result = t.get("result")
                if result in (1, -1):
                    print(f"  -> direction {result:+d}{' (changed)' if t.get('changed') else ' (unchanged)'}")
                else:
                    print("  -> skipped" if result is None else "  -> no movement detected (unchanged)")
                robot.calib_direction_cancel()
            robot.calib_direction_cancel()
        for j in (robot.joints[n] for n in names):
            if j.wrap_warning():
                print("WARNING:", j.wrap_warning())
        if robot.calib_dirty and (args.yes or confirm(f"Save to {robot.cfg.calib_path.name}?", default=True)):
            backup = robot.calib_save()
            print(f"saved{f' (old file kept as {backup})' if backup else ''}")
    finally:
        robot.disconnect()


def cmd_setup(args):
    robot = make_robot(args)
    try:
        mode = "position (single-turn)" if args.single_turn else "extended position (multi-turn)"
        if not args.yes and not confirm(f"Write EEPROM of all online motors: {mode} mode, return delay "
                                        f"{args.return_delay} µs. Torque goes off. Continue?"):
            return
        robot.setup_motors(multi_turn=not args.single_turn, return_delay_us=args.return_delay)
        print(status_table(robot))
    finally:
        robot.disconnect()


def cmd_set_id(args):
    robot = make_robot(args)
    try:
        robot.set_id(args.old, args.new)
    finally:
        robot.disconnect()


def cmd_set_baud(args):
    robot = make_robot(args)
    try:
        ids = [int(i) for i in args.ids.split(",")] if args.ids else None
        res = robot.set_baud(args.new_baud, ids)
        print(f"answering at {args.new_baud}: {res['ok']}; missing: {res['missing']}")
        print(f"From now on connect with --baud {args.new_baud} (or let it auto-detect).")
    finally:
        robot.disconnect()


def cmd_led(args):
    robot = make_robot(args)
    try:
        robot.led(args.id, args.seconds)
        time.sleep(args.seconds + 0.2)
    finally:
        robot.disconnect()


def cmd_reboot(args):
    robot = make_robot(args)
    try:
        robot.reboot(args.id)
    finally:
        robot.disconnect()


def cmd_dashboard(args):
    from .server import serve
    robot = make_robot(args, connect=False)
    robot.echo_log = True
    if args.sim or args.port:
        try:
            robot.connect(port=args.port, baud=args.baud, protocol=args.protocol, sim=args.sim,
                          sim_options={"protocol": args.sim_protocol, "baud": args.sim_baud, "mode": args.sim_mode},
                          require_motor=False)
        except Exception as e:
            print(f"Could not connect ({e}); connect from the dashboard instead.")
    serve(robot, host=args.host, port=args.http_port, open_browser=args.open)


# ----------------------------------------------------------------------------- argument parsing
def build_parser():
    common = argparse.ArgumentParser(add_help=False)
    g = common.add_argument_group("connection")
    g.add_argument("--port", help="serial port of the USB-RS485 adapter (default: first adapter found)")
    g.add_argument("--baud", type=int, help="baud rate (default: auto-detect)")
    g.add_argument("--protocol", type=int, choices=(1, 2), help="Dynamixel protocol (default: auto-detect)")
    g.add_argument("--sim", action="store_true", help="use simulated motors instead of hardware")
    g.add_argument("--sim-protocol", type=int, default=2, choices=(1, 2), help="protocol of the simulated motors")
    g.add_argument("--sim-baud", type=int, default=1_000_000, help="baud rate of the simulated motors")
    g.add_argument("--sim-mode", default="single", choices=("single", "multi"),
                   help="simulated motors start in single-turn (factory) or multi-turn mode")
    g = common.add_argument_group("files")
    g.add_argument("--urdf", help="URDF file (default URDF/rumi_printed.urdf)")
    g.add_argument("--ids-file", help="motor ID file (default assign_motor.yaml)")
    g.add_argument("--calib", help="calibration file (default URDF/joint_mapping.json)")

    ap = argparse.ArgumentParser(prog="python -m rumi_control", description="Rumi quadruped control (Dynamixel "
                                 "MX-64 over USB-RS485)", formatter_class=argparse.RawDescriptionHelpFormatter,
                                 epilog=__doc__)
    sub = ap.add_subparsers(dest="cmd", required=True)
    p = sub.add_parser("ports", parents=[common], help="list serial ports")
    p.set_defaults(fn=cmd_ports)
    p = sub.add_parser("urdf", parents=[common], help="show the URDF")
    p.set_defaults(fn=cmd_urdf)
    p = sub.add_parser("ids", parents=[common], help="motor ID map")
    p.add_argument("--check", action="store_true", help="ping the motors")
    p.set_defaults(fn=cmd_ids)
    p = sub.add_parser("scan", parents=[common], help="find motors on any baud rate / protocol")
    p.add_argument("--max-id", type=int, default=30)
    p.add_argument("--protocols", default="2,1")
    p.add_argument("--bauds", help="comma separated, default: common rates")
    p.set_defaults(fn=cmd_scan)
    p = sub.add_parser("status", parents=[common], help="motor status")
    p.add_argument("--watch", action="store_true")
    p.set_defaults(fn=cmd_status)
    p = sub.add_parser("torque", parents=[common], help="torque on/off")
    p.add_argument("state", choices=("on", "off"))
    p.add_argument("joints", nargs="*")
    p.add_argument("--yes", action="store_true")
    p.set_defaults(fn=cmd_torque)
    p = sub.add_parser("pose", parents=[common], help="go to a named pose")
    p.add_argument("name")
    p.add_argument("--time", type=float, default=2.0)
    p.set_defaults(fn=cmd_pose)
    p = sub.add_parser("move", parents=[common], help="move one joint")
    p.add_argument("joint")
    p.add_argument("deg", type=float)
    p.add_argument("--time", type=float, default=1.5)
    p.set_defaults(fn=cmd_move)
    p = sub.add_parser("lie-down", parents=[common], help="lower the body to 'rest', then torque off")
    p.set_defaults(fn=cmd_lie_down)
    p = sub.add_parser("clear-errors", parents=[common], help="clear motor alarms (overload, overheating...)")
    p.set_defaults(fn=cmd_clear_errors)
    p = sub.add_parser("calibrate", parents=[common], help="interactive calibration")
    p.add_argument("--joints", nargs="*", help="joints or legs (default: all)")
    p.add_argument("--direction", action="store_true", help="also test each joint's direction")
    p.add_argument("--yes", action="store_true", help="save without asking")
    p.set_defaults(fn=cmd_calibrate)
    p = sub.add_parser("setup", parents=[common], help="EEPROM setup of the motors")
    p.add_argument("--single-turn", action="store_true", help="position mode instead of extended position mode")
    p.add_argument("--return-delay", type=int, default=0, help="return delay in µs (default 0)")
    p.add_argument("--yes", action="store_true")
    p.set_defaults(fn=cmd_setup)
    p = sub.add_parser("set-id", parents=[common], help="change a motor ID")
    p.add_argument("old", type=int)
    p.add_argument("new", type=int)
    p.set_defaults(fn=cmd_set_id)
    p = sub.add_parser("set-baud", parents=[common], help="change the baud rate of the motors")
    p.add_argument("new_baud", type=int, metavar="BAUD", help="new baud rate (connect with --baud OLD if needed)")
    p.add_argument("--ids", help="comma separated IDs (default: all online)")
    p.set_defaults(fn=cmd_set_baud)
    p = sub.add_parser("led", parents=[common], help="blink a motor LED to find it")
    p.add_argument("id", type=int)
    p.add_argument("--seconds", type=float, default=3.0)
    p.set_defaults(fn=cmd_led)
    p = sub.add_parser("reboot", parents=[common], help="reboot a motor (clears hardware errors, Protocol 2.0)")
    p.add_argument("id", type=int)
    p.set_defaults(fn=cmd_reboot)
    p = sub.add_parser("dashboard", parents=[common], help="web dashboard")
    p.add_argument("--host", default="127.0.0.1", help="0.0.0.0 to reach it from other computers (no password!)")
    p.add_argument("--http-port", type=int, default=8000)
    p.add_argument("--open", action="store_true", help="open the browser")
    p.set_defaults(fn=cmd_dashboard)
    return ap


def main(argv=None):
    args = build_parser().parse_args(argv)
    try:
        args.fn(args)
    except (RobotError, ValueError) as e:
        print(f"Error: {e}", file=sys.stderr)
        return 1
    except KeyboardInterrupt:
        return 130
    return 0
