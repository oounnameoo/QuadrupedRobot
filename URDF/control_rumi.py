"""Render and control the RUMI URDF with PyBullet.   pip install pybullet numpy
  python control_rumi.py                 GUI: stand, with a slider per joint
  python control_rumi.py --demo          GUI: simple stepping-in-place motion
  python control_rumi.py --headless --save stand.png   no window, save a picture"""
import argparse, time
import numpy as np, pybullet as p, pybullet_data

ap = argparse.ArgumentParser()
ap.add_argument("--demo", action="store_true"); ap.add_argument("--headless", action="store_true")
ap.add_argument("--save"); ap.add_argument("--urdf", default="rumi_printed.urdf"); ap.add_argument("--seconds", type=float, default=0)
args = ap.parse_args()
KP, KD, TAU_MAX, DT = 20.0, 0.5, 6.0, 1/500          # kp from the authors' XML, 6 N·m torque limit

p.connect(p.DIRECT if args.headless else p.GUI)
p.setAdditionalSearchPath(pybullet_data.getDataPath()); p.setGravity(0, 0, -9.81); p.setTimeStep(DT)
p.loadURDF("plane.urdf")
robot = p.loadURDF(args.urdf, [0, 0, 0.30], flags=p.URDF_USE_INERTIA_FROM_FILE)
joints = {p.getJointInfo(robot, i)[1].decode(): i for i in range(p.getNumJoints(robot))}
names = list(joints)
lim = {n: p.getJointInfo(robot, i)[8:10] for n, i in joints.items()}
for i in joints.values(): p.setJointMotorControl2(robot, i, p.VELOCITY_CONTROL, force=0)  # we apply torques ourselves
p.changeDynamics(robot, -1, linearDamping=0, angularDamping=0)
ARMATURE = 0.01623          # motor rotor inertia from the authors' XML; PyBullet has no 'armature', so add it to each moving link
for i in joints.values():
    d = np.array(p.getDynamicsInfo(robot, i)[2]); p.changeDynamics(robot, i, localInertiaDiagonal=(d + ARMATURE).tolist(), jointDamping=0.0, linearDamping=0, angularDamping=0)

STAND = {"hip": 0.0, "thigh": 0.45, "calf": 0.89}     # right-side values; left legs use the opposite sign
def stand_pose():
    q = {}
    for n in names:
        leg, kind = n.split("_")[0], n.split("_")[1]
        s = -1 if leg in ("FL", "BL") else 1
        q[n] = STAND[kind] * (s if kind != "hip" else 1)
    return q
target = stand_pose()
for n, i in joints.items(): p.resetJointState(robot, i, target[n])

sliders = {}
if not args.headless:
    for n in names: sliders[n] = p.addUserDebugParameter(n, lim[n][0], lim[n][1], target[n])
    p.resetDebugVisualizerCamera(0.9, 40, -20, [-0.14, -0.05, 0.1])

def step(t):
    if sliders: q = {n: p.readUserDebugParameter(sliders[n]) for n in names}
    elif args.demo: q = demo_pose(t)
    else: q = target
    for n, i in joints.items():
        pos, vel = p.getJointState(robot, i)[:2]
        tau = np.clip(KP*(np.clip(q[n], *lim[n]) - pos) - KD*vel, -TAU_MAX, TAU_MAX)
        p.setJointMotorControl2(robot, i, p.TORQUE_CONTROL, force=float(tau))
    p.stepSimulation()

def demo_pose(t):                        # diagonal pairs lift alternately (trot-in-place style)
    q = dict(target)
    for leg, phase in (("FL", 0), ("BR", 0), ("FR", np.pi), ("BL", np.pi)):
        lift = max(0.0, np.sin(2*np.pi*1.5*t + phase))
        s = -1 if leg in ("FL", "BL") else 1
        q[f"{leg}_thigh_joint"] = s*(0.45 - 0.25*lift); q[f"{leg}_calf_joint"] = s*(0.89 + 0.45*lift)
    return q

def snapshot(path, w=900, h=600):
    pos, orn = p.getBasePositionAndOrientation(robot)
    view = p.computeViewMatrixFromYawPitchRoll(pos, 0.85, 40, -18, 0, 2)
    proj = p.computeProjectionMatrixFOV(50, w/h, 0.05, 5)
    img = p.getCameraImage(w, h, view, proj)[2]
    from PIL import Image; Image.fromarray(np.reshape(img, (h, w, 4))[:, :, :3].astype(np.uint8)).save(path)

T = args.seconds or (3.0 if args.headless else 1e9); t = 0.0
while t < T:
    step(t); t += DT
    if not args.headless: time.sleep(DT)
pos, orn = p.getBasePositionAndOrientation(robot)
print("base height %.3f m, roll/pitch %s deg" % (pos[2], np.round(np.degrees(p.getEulerFromQuaternion(orn)[:2]), 1)))
if args.save: snapshot(args.save)
