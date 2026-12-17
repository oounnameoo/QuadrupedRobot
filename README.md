# Rumi control

Control software for **Rumi**, a 12-joint quadruped driven by Dynamixel **MX-64** motors on a
**USB → RS-485** bus. It has a web dashboard, a command line and a Python API.

Rumi is the open-source, low-cost quadruped by Vishwanath R:
**[RUMI project page](https://vishcomestrue.github.io/rumi-open-source-quadruped/)**. This repository is a
separate control application for a Rumi build; see [Credits](#13-credits).

It reads three files and nothing else:

| File | What it holds |
|---|---|
| `URDF/rumi_printed.urdf` | links, joints, limits, meshes (the 3-D model) |
| `assign_motor.yaml` | which motor ID drives which joint |
| `URDF/joint_mapping.json` | calibration: zero and direction of every joint (rewritten when you save a calibration) |

**What you can do**

- **URDF**: 3-D model with the live pose and motor-ID labels; kinematic tree, joint and link tables.
- **Status**: angle, command, raw position, velocity, current, load % (motor output), voltage, temperature,
  mode and errors of all 12 motors, about 50 times per second. Alerts and a log.
- **Calibrate**: capture the zero pose, test or flip each joint's direction, save (with backups).
- **Motor IDs**: ID map (click a motor to blink its LED), scan every protocol and baud rate, change IDs,
  assign a new motor to a joint, change the baud rate, EEPROM setup, reboot, read the control table.
- **Control**: torque on/off, E-STOP, named poses (zero, stand, crouch, tall, sit, wide, rest), lie down, body
  pose (inverse kinematics), one slider per joint, an experimental trot.
- **Overload protection**: a balanced stand that shares the weight evenly between the legs, a watch on every
  motor's output that lies the robot down before a motor trips, and a load report for every move
  (section 8).
- Both Dynamixel protocols, auto-detected: MX-64 with 1.0 firmware (Protocol 1.0) and MX-64(2.0) (Protocol 2.0).
- A **simulator** (`--sim`) that emulates the motors byte for byte, to try everything without the robot.
  Its motors carry the robot's weight, so loads and currents look like the real ones.

---

## 1. Install

Python 3.9 or newer.

```
cd Dog
python -m pip install -r requirements.txt
```

## 2. Wiring: USB + RS-485

```
 PC ──USB── adapter (U2D2, USB2Dynamixel or a USB-RS485 dongle)
               │ D+  D-  GND
               └──────────────── MX-64R ── MX-64R ── ... (daisy chain, all 12 motors)
                                    │
 12 V supply ── power hub ──────────┘ (12 V and GND into the chain)
```

- The MX-64**R** has a 4-pin RS-485 connector: GND, VDD (12 V), D+, D-. Use the RS-485 versions; the
  MX-64**T** (TTL) needs a TTL port instead.
- **The USB adapter does not power the motors.** Feed 12 V (10 to 14.8 V) through a power hub
  (U2D2 Power Hub, SMPS2Dynamixel or similar). Twelve MX-64 can draw well over 10 A when the robot
  moves; use a supply or battery that can deliver it (12 V, 10 A or more). The adapter and the supply
  share GND.
- **Keep the 12 V wiring short and thick.** All 12 motors share the supply through the daisy chain, so the
  motors at the far end see the largest voltage drop. Feed the chain from the power hub with short cables;
  for a long chain, feed it at two points. A weak supply is a common cause of overload trips: the motors
  lose torque as the voltage sags. The Status tab shows the lowest supply voltage, and every move's report
  in the log shows the lowest voltage during the move. It should stay above about 11 V.
- **USB2Dynamixel**: set its switch to RS-485 and use the 4-pin port.
- **Generic USB-RS485 dongles** (CH340, CP210x, FTDI): A/D+ to D+, B/D- to D-. If nothing answers, swap
  the two data wires: makers do not agree on A and B. Dongles that echo their own transmission are
  detected and handled automatically.
- Keep the bus short. If the Status tab shows missed replies at 1 Mbps on a long chain, try a 120 Ω
  resistor across D+/D- at the far end, or a lower baud rate.
- **FTDI latency timer (important for speed).** FTDI adapters (U2D2, USB2Dynamixel) wait 16 ms by default
  before passing data on, which limits the control loop. Set it to 1 ms:
  - Windows: Device Manager → Ports (COM & LPT) → USB Serial Port (COMx) → Properties → Port Settings →
    Advanced → Latency Timer (msec) = 1. Then unplug and replug the adapter.
  - Linux: `echo 1 | sudo tee /sys/bus/usb-serial/devices/ttyUSB0/latency_timer`

  `python -m rumi_control ports` and the dashboard's port list show the current value.

## 3. Quick start

```
python -m rumi_control ports                  # find the adapter, e.g. COM6 or /dev/ttyUSB0
python -m rumi_control ids --check            # ping the 12 IDs of assign_motor.yaml
python -m rumi_control dashboard --open       # web dashboard on http://127.0.0.1:8000
python -m rumi_control dashboard --sim --open # the same without the robot (simulated motors)
```

In the dashboard, choose the port, leave baud and protocol on **Auto**, and press **Connect**.
The connection is auto-detected: Protocol 2.0 and 1.0 at the usual baud rates.

## 4. First-time motor setup

New MX-64 motors leave the factory with **ID 1 at 57600 bps**. Do these steps once:

1. **IDs.** Connect one new motor at a time. Then use **Motors & IDs → Assign a new motor to a joint**:
   pick the joint and press **Find it**. The dashboard searches every protocol and baud rate and gives the
   motor that joint's ID (from `assign_motor.yaml`) and the bus baud rate. From the command line:
   `python -m rumi_control set-id 1 4 --baud 57600`.
2. **Baud rate 1 Mbps.** Use **Motors & IDs → Baud rate → 1000000**, or
   `python -m rumi_control set-baud 1000000`. At 57600 bps the control loop only reaches about 8 Hz.
3. **Setup.** Use **Motors & IDs → Setup**, or `python -m rumi_control setup`. This writes extended position
   (multi-turn) mode and a return delay of 0 µs into every motor's EEPROM.

### Why extended position mode: the 0/360° limit

In the factory position mode, an MX-64 can only be commanded inside one turn, from 0 to 4095 counts
(0 to 360°). With the current calibration, four joints have their URDF range crossing the motor's 0/360° point:

| Joint (ID) | Reachable in single-turn mode | URDF range |
|---|---|---|
| FL_thigh (5) | -40.4° … +39.0° | -69.9° … +39.0° |
| FR_thigh (2) | -69.9° … +40.3° | -69.9° … +69.9° |
| BL_hip (10)  | -1.0° … +27.5°  | -29.8° … +27.5° |
| BR_thigh (8) | -49.3° … +69.9° | -69.9° … +69.9° |

The controller never sends these joints the long way round. It narrows their range to what the motor
can reach, and refuses torque while a joint rests on the wrong side of the 0/360° point. The Setup step
removes the limit, and the calibration stays valid.

## 5. Calibration

A joint's **zero** is the motor reading at which the joint is at 0 in the URDF. Its **direction** says
whether the motor counts up (+1) or down (-1) when the joint angle grows.

**Zero pose** (all joint angles 0): the body is level and each leg is folded flat:
- hip 0: the leg plane is vertical, not tilted in or out
- thigh pointing straight backwards, horizontal
- calf folded forwards under the thigh

In the dashboard, the **Calibrate** tab shows this pose as a blue ghost over the live model.

1. **Torque OFF** (support the robot first).
2. Put the robot in the zero pose by hand. A correct pose reads about 0° on every joint.
3. **Capture all 12** (or **Capture** on one joint). The table and the toast show how much each zero changed.
4. **Check directions.** Move each joint by hand: the 3-D model must move the same way. If one does not,
   press **Test +** and move that joint in the + direction shown in the table, or press **Flip**.
5. **Save to joint_mapping.json.** The previous file is kept in `URDF/calib_backups/`.

From the command line: `python -m rumi_control calibrate --direction`. It is interactive, with a live table.

Torque on is refused when a joint reads more than 10° outside its URDF range. That almost always means
a wrong zero or direction.

## 6. Dashboard

| Tab | Contents |
|---|---|
| Status | summary tiles (online, torque, temperature, supply, max load, loop rate, missed replies) and the live motor table |
| Control | poses with duration, Lie down, the last move's load report, body-pose sliders, trot, one slider per joint, speed and overload-protection settings |
| Calibrate | the procedure above, the 0/360° warning with a one-click fix |
| Motors & IDs | ID map, scan, change ID, assign a new motor, baud rate, EEPROM setup, per-motor info and reboot |
| URDF | robot summary, kinematic tree with IDs and calibration, joint and link tables, static load per pose |

- **3-D view**: the solid model is the measured pose. The blue ghost is the command (or the zero pose while
  calibrating). Labels show motor IDs: green online, orange torque on, red error or offline.
  Click a part to select its joint; a yellow arrow shows its axis.
- **E-STOP**: the red button or the **Esc** key broadcasts *torque off* to every motor on the bus.
- **Alerts**: live problems. **Clear errors** appears there when a motor reports an error.
- Links to tabs work, e.g. `http://127.0.0.1:8000/#calib`. Add `?poll` if a proxy breaks the live stream.
- The 3-D view loads three.js from cdn.jsdelivr.net. For a robot network without internet, put these
  three.js 0.170.0 files into `rumi_control/web/vendor/three/`, keeping their folders:
  `build/three.module.js`, `examples/jsm/controls/OrbitControls.js` and `examples/jsm/loaders/STLLoader.js`.
  Everything except the 3-D view works offline anyway.
- The dashboard has no password. It listens on 127.0.0.1 only, unless you start it with `--host 0.0.0.0`.

## 7. Command line

`python -m rumi_control <command> --help` shows every option.

| Command | Does |
|---|---|
| `ports` | list serial ports and USB-RS485 adapters, with the FTDI latency |
| `urdf` | kinematic tree, joints, limits, IDs, masses, static load per pose (no hardware needed) |
| `ids [--check]` | ID map from assign_motor.yaml; `--check` pings the motors |
| `scan [--bauds 57600,1000000] [--protocols 2,1] [--max-id 252]` | find motors on any baud rate and protocol |
| `status [--watch]` | motor table |
| `torque on\|off [FL FR_hip_joint ...]` | torque for joints, legs, or all |
| `pose stand [--time 2]` | go to a named pose (zero, stand, crouch, tall, sit, wide, rest) |
| `lie-down` | lower the body to `rest`, then torque off |
| `clear-errors` | reboot motors that report an error (Protocol 1.0: give their torque back) |
| `move FL_hip_joint 10 [--time 1]` | move one joint (URDF degrees) |
| `calibrate [--joints FL] [--direction]` | interactive calibration |
| `setup [--single-turn] [--return-delay 0]` | EEPROM setup (see section 4) |
| `set-id OLD NEW`, `set-baud BAUD [--ids 1,2]`, `led ID`, `reboot ID` | motor administration |
| `dashboard [--open] [--http-port 8000] [--host 127.0.0.1]` | web dashboard |

Common options: `--port COM6`, `--baud 1000000` and `--protocol 2` (auto-detected when left out);
`--sim` for simulated motors that carry the robot's weight (`--sim-protocol`, `--sim-baud`,
`--sim-mode single|multi`);
`--urdf`, `--ids-file` and `--calib` for other files.

## 8. Load and overload

An MX-64 stops itself with an **overload** error when it runs at full output for a while (torque off, the
LED blinks). The leg then gives way, and the other motors suddenly carry more.

**Why the back calves overloaded.** Computed from the URDF masses, the robot's centre of mass lies 49 mm
behind the middle of its feet in the stand of `control_rumi.py` (hip 0, thigh 0.45, calf 0.89 rad, mirrored
on the left legs). The back legs carry twice the load of the front legs:

| Pose | Centre of mass vs. middle of the feet | Front calves | Back calves |
|---|---|---|---|
| original stand | 49 mm behind | 0.6 N·m | **1.37 N·m** |
| zero (calibration pose) | 61 mm behind | 0.65 N·m | **1.80 N·m** |
| **stand** (balanced, now the default) | centred | 0.77 N·m | 0.77 N·m |
| rest (lowest pose, same feet) | 3 mm in front | 0.78 N·m | 0.74 N·m |

`python -m rumi_control urdf` and the dashboard's **URDF** tab show this table for every pose. These are
static loads. Moving, a weak supply, calibration errors (legs pushing against each other) and parts that
are not in the URDF (a battery) add to them.

**What changed.**
- **Balanced stand.** `stand` now has its feet 59 mm further back than the original stand, at the same
  height, so the centre of mass sits over the middle of the feet and every calf holds the same 0.77 N·m.
  The largest joint torque drops from 1.37 to 0.77 N·m. `tall`, `crouch`, `sit`, `wide`, the body-pose
  sliders and the trot all use the new footprint.
- **rest and Lie down.** `rest` is the lowest pose on the same feet, 17 cm below the stand. **Lie down**
  (Control tab, or `python -m rumi_control lie-down`) lowers the body to `rest` along a computed path that
  keeps the feet in place, then switches torque off. Use it to park the robot. `zero` is a calibration pose,
  not a resting pose: the back calves hold 1.8 N·m there.
- **Load %** (Status tab) is each motor's output in % of its maximum: Present PWM / PWM Limit on Protocol
  2.0, Present Load on 1.0. It warns at 70 %. A powered joint that stays at 90 % or more for 0.5 s is
  handled as a fault *before* the motor trips (Control tab → Overload protection changes these values).
- **Faults are handled once, when they appear**: overload protection, a motor that lost torque (overload,
  overheating) or stopped answering, a motor at 75 °C or more, a supply below 9.8 V for 0.3 s. What happens
  is the **fault action**:
  - *lie down, then torque off* (default): the robot lowers itself to `rest`, then lets go;
  - *stop and hold position*: the motion stops, the powered joints hold;
  - *torque off at once*.

  The log says what happened and why, with the peak load and the lowest voltage of the interrupted move.
  After that the controls work again; the alert stays until the cause is gone.
- **Clear errors** (Alerts card, or `python -m rumi_control clear-errors`) reboots the motors that report an
  error (Protocol 2.0), or gives them their torque back (Protocol 1.0, which zeroes Torque Limit on an
  alarm). Torque on is refused while a motor reports an error.
- Every finished move logs its **peak load** and **lowest supply voltage**, e.g.
  `pose 'stand' finished · peak load BL_calf 14% 0.67 A, BR_calf 13% 0.65 A; lowest supply 11.8 V`.

**If a motor still overloads**, the log and the Status tab show where to look:
1. **Supply.** The lowest supply during the move is below about 11 V: use a stronger supply or battery, and
   shorter and thicker wires (section 2).
2. **Uneven load in the stand.** With the robot standing, the four calves should show a similar Load %.
   If the back ones are clearly higher, the real centre of mass is further back than the URDF says
   (battery, electronics). Move that weight forwards.
3. **Calibration.** A wrong zero makes a leg push against the others: that leg shows a much higher Load %
   than its mirror leg. Recalibrate it (section 5).
4. **Mechanics.** A leg that touches the body, a cable or its end stop keeps its motor at full output.
5. **Setup.** Run Setup (section 4) on all motors.

## 9. Safety

- Support the robot (stand or harness) for the first moves and for the trot. The trot is open loop and
  experimental.
- **Torque on is refused** when a motor does not answer, is not calibrated, is not in a position mode,
  reports a hardware error, reads outside its URDF range, or rests past its 0/360° point. The refusal
  message names each joint and the reason.
- When torque comes on, each joint holds where it is: the goal is set to the present position first.
  Moves are smooth (minimum jerk) and limited to the URDF range. The speed is limited (3 rad/s by default,
  set in the Control tab), and the motor's own profile velocity is set too.
- The monitor checks every motor all the time. Faults (a motor error, near-overload output, ≥ 75 °C, a
  supply below 9.8 V, a powered motor that stops answering) trigger the fault action of section 8 once.
  The default action lies the robot down, then switches torque off. Warnings start at 70 % output, 65 °C
  and 10.8 V. The motors' own shutdown protection still cuts torque on overload or overheating.
- Torque on is also refused while a motor is at 75 °C or more, or gets less than 9.8 V.
- ID, baud rate, setup and scan only work with torque off.

## 10. Python API

```python
from rumi_control.robot import Robot

robot = Robot()                      # loads the URDF, assign_motor.yaml and joint_mapping.json
robot.connect(port="COM6")           # protocol and baud rate auto-detected; sim=True for the simulator
robot.torque_on()
robot.go_to_pose("stand", 2.0)       # returns at once, the move runs in the control loop
...
state = robot.snapshot()             # everything the dashboard shows
robot.update_settings({"fault_action": "hold", "effort_stop": 85})
robot.lie_down()                     # lower to 'rest', then torque off
robot.clear_errors()                 # after an overload trip
robot.kin.static_load(robot.kin.poses["stand"])["torque"]   # N·m per joint, from the URDF masses
robot.disconnect()
```

## 11. Tests

```
python -m unittest discover -s tests -v
```

The tests use the simulator; they need no hardware and take about a minute. They work on a temporary copy
of the calibration, so `URDF/joint_mapping.json` is never written.

## 12. Code

| File | Role |
|---|---|
| `rumi_control/dxl.py` | Dynamixel layer: MX-64 control tables (Protocol 1.0 and 2.0), USB-RS485 port, group reads, adapter detection |
| `rumi_control/robot.py` | controller: 50 Hz loop, calibration, safety, motions, motor administration |
| `rumi_control/kinematics.py` | URDF parser, forward and inverse kinematics, static load, balanced poses, trot (pure Python) |
| `rumi_control/config.py` | reads assign_motor.yaml and joint_mapping.json, saves calibrations |
| `rumi_control/sim.py` | simulated motors that speak the real packet protocols and carry the robot's weight |
| `rumi_control/server.py`, `web/` | dashboard: HTTP server and browser page |
| `rumi_control/cli.py` | command line |

Note on the ROBOTIS SDK: in dynamixel-sdk 4.1.0, `GroupBulkRead` fails on Protocol 1.0 (it calls
`bulkReadTx` with the wrong arguments). Both SDK group readers also give up on all motors when one is
missing. This code therefore does its own sync and bulk reads, which keep working when a motor drops out.

## 13. Credits

The robot is **RUMI — An Open Source, Low Cost, Servo-Actuated Quadruped** by Vishwanath R:

- Project page: https://vishcomestrue.github.io/rumi-open-source-quadruped/
- Hardware and deployment: https://github.com/vishcomestrue/rumi-open-source-quadruped
- Training (mjlab): https://github.com/vishcomestrue/rumi-mjlab

`URDF/rumi.xml` (the authors' MuJoCo model) and the meshes in `URDF/meshes/` and `URDF/assets/` come from
that project, and `URDF/rumi_printed.urdf` is generated from them (`URDF/generate_urdf_printed.py`).

If Rumi is useful in your research, the authors ask you to cite the thesis:

```bibtex
@mastersthesis{rumi2026,
  title  = {Sim-to-Real Policy Transfer on a Low-Cost Servo Quadruped under Sensor and Actuator Constraints},
  author = {Vishwanath R},
  school = {Indian Institute of Technology Jodhpur},
  year   = {2026},
  note   = {M.Tech, Robotics and Mobility Systems}
}
```

Motor communication uses the ROBOTIS [Dynamixel SDK](https://github.com/ROBOTIS-GIT/DynamixelSDK).

## 14. License

GPL-3.0, the same license as the upstream
[Rumi hardware repository](https://github.com/vishcomestrue/rumi-open-source-quadruped). See [LICENSE](LICENSE).
