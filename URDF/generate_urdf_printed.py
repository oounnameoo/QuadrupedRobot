"""RUMI URDF built from the PRINTED parts. Visuals = your STL files; mass/inertia = computed from them.
   pip install mujoco trimesh numpy ;   python generate_urdf_printed.py [--payload KG]
Edit the constants below, then re-run. Frames/joints/limits come from the authors' rumi.xml (unchanged)."""
import argparse, json, xml.etree.ElementTree as ET
from pathlib import Path
import numpy as np, mujoco, trimesh

PETG_DENSITY = 1270.0      # kg/m3, solid PETG
INFILL_FACTOR = 0.5        # effective solid fraction of your walls+infill (ESTIMATE: weigh a real part and tune)
MOTOR_MASS = 0.126         # kg per MX-64R (ESTIMATE, check your motor's label/datasheet)
MAX_VELOCITY = 6.0         # rad/s, ASSUMED
HARDWARE_PER_JOINT = 0.012 # kg: horn, screws, inserts, bearings/washers per joint (ESTIMATE)
ap = argparse.ArgumentParser(); ap.add_argument("--payload", type=float, default=0.0,
    help="extra kg on the body: Raspberry Pi, U2D2, IMU, battery, wiring"); args = ap.parse_args()
HERE = Path(__file__).parent; MESH = HERE/"meshes"
m = mujoco.MjModel.from_xml_path(str(HERE/"rumi.xml"))
poses = {k: [np.array(T) for T in v] for k, v in json.load(open(HERE/"poses.json")).items()}
roll, (pitch, knee) = poses["body_with_motor_v2"], poses["upper_leg_with_motor_v2"]
flip = trimesh.transformations.rotation_matrix(np.pi, [1, 0, 0]); flip[2, 3] = -20.0   # bushing on the motor's rear face
I4 = np.eye(4)
# link -> [(mesh file, transform in link frame [mm], kind)]
PARTS = {
 "body": [(f, I4, "print") for f in ("body_front", "body_rear", "splice_top", "splice_bottom")]
       + [("motor", T, "motor") for T in roll] + [("hip_roll_bushing_x4", T @ flip, "print") for T in roll],
 "hip": [("coupler_v2", I4, "print")],
 "thigh": [("upper_leg_no_motor_v2", I4, "print"), ("motor", pitch, "motor"), ("motor", knee, "motor"),
           ("knee_bushing_x4", knee @ flip, "print")],
 "calf": [("lower_leg_v2", I4, "print")]}
_cache = {}
def mesh(name):
    if name not in _cache:
        t = trimesh.load(MESH/f"{name}.stl"); t.apply_scale(0.001); _cache[name] = t   # metres
    return _cache[name]
def R(q): r = np.zeros(9); mujoco.mju_quat2Mat(r, q); return r.reshape(3, 3)
def rpy(M):
    y = np.arctan2(M[1,0], M[0,0]); p = np.arcsin(-np.clip(M[2,0], -1, 1)); r = np.arctan2(M[2,1], M[2,2])
    if abs(M[2,0]) > 0.99999: y, p, r = np.arctan2(-M[0,1], M[1,1]), np.sign(-M[2,0])*np.pi/2, 0.0
    return r, p, y
f = lambda v: " ".join(f"{x:.6g}" for x in v)
def origin(pos, M): return f'<origin xyz="{f(pos)}" rpy="{f(rpy(M))}"/>'

def mass_props(kind_name, extra=0.0, joints=0):
    comps = []
    for name, T, kind in PARTS[kind_name]:
        t = mesh(name); Rm = T[:3, :3]; c = Rm @ t.center_mass + T[:3, 3] * 0.001
        if kind == "motor": mass = MOTOR_MASS
        else: mass = t.volume * PETG_DENSITY * INFILL_FACTOR
        I = Rm @ (t.moment_inertia / t.volume * mass) @ Rm.T       # about the part's own COM
        comps.append((mass, c, I))
    if extra: comps.append((extra, np.zeros(3), np.zeros((3, 3))))   # lumped (hardware/payload) at link origin
    M = sum(c[0] for c in comps); com = sum(c[0]*c[1] for c in comps) / M
    I = sum(c[2] + c[0]*((np.dot(c[1]-com, c[1]-com))*np.eye(3) - np.outer(c[1]-com, c[1]-com)) for c in comps)
    return M, com, I

out = ['<?xml version="1.0"?>', '<robot name="rumi_printed">']; total = 0; report = {}
for b in range(1, m.nbody):
    name = m.body(b).name; role = "body" if name == "body" else name.split("_")[1]
    if role == "body": extra = args.payload + HARDWARE_PER_JOINT*4
    elif role == "thigh": extra = HARDWARE_PER_JOINT*2
    else: extra = HARDWARE_PER_JOINT*0
    M, com, I = mass_props(role, extra); total += M; report[name] = round(M, 3)
    out += [f'  <link name="{name}">', '    <inertial>', f'      <origin xyz="{f(com)}" rpy="0 0 0"/>', f'      <mass value="{M:.6g}"/>',
            f'      <inertia ixx="{I[0,0]:.6g}" ixy="{I[0,1]:.6g}" ixz="{I[0,2]:.6g}" iyy="{I[1,1]:.6g}" iyz="{I[1,2]:.6g}" izz="{I[2,2]:.6g}"/>', '    </inertial>']
    for pname, T, kind in PARTS[role]:                    # visuals: your printed parts + motors
        col = {"print": "0.85 0.87 0.9 1", "motor": "0.12 0.12 0.12 1"}[kind]
        if pname.endswith("bushing_x4"): col = "0.18 0.8 0.44 1"
        if pname == "coupler_v2": col = "1 0.45 0.14 1"
        if pname.startswith("splice"): col = "0.95 0.76 0.06 1"
        out += ['    <visual>', f'      {origin(T[:3,3]*0.001, T[:3,:3])}',
                f'      <geometry><mesh filename="meshes/{pname}.stl" scale="0.001 0.001 0.001"/></geometry>',
                f'      <material name="{pname}"><color rgba="{col}"/></material>', '    </visual>']
    for g in range(m.ngeom):                              # collision primitives from the authors' model
        if m.geom_bodyid[g] != b or m.geom_type[g] == mujoco.mjtGeom.mjGEOM_MESH: continue
        gp, gM, t, s = m.geom_pos[g], R(m.geom_quat[g]), m.geom_type[g], m.geom_size[g]
        def prim(geom, off=(0,0,0)): return ['    <collision>', f'      {origin(gp + gM@np.array(off), gM)}', f'      <geometry>{geom}</geometry>', '    </collision>']
        if t == mujoco.mjtGeom.mjGEOM_SPHERE: out += prim(f'<sphere radius="{s[0]:.6g}"/>')
        elif t == mujoco.mjtGeom.mjGEOM_CAPSULE:
            out += prim(f'<cylinder radius="{s[0]:.6g}" length="{2*s[1]:.6g}"/>')
            for z in (-s[1], s[1]): out += prim(f'<sphere radius="{s[0]:.6g}"/>', (0, 0, z))
    out.append('  </link>')
force = float(abs(m.actuator_forcerange).max())
for j in range(m.njnt):
    if m.jnt_type[j] == mujoco.mjtJoint.mjJNT_FREE: continue
    c = m.jnt_bodyid[j]; p = m.body_parentid[c]; lo, hi = m.jnt_range[j]; d = m.jnt_dofadr[j]
    out += [f'  <joint name="{m.joint(j).name}" type="revolute">', f'    <parent link="{m.body(p).name}"/>', f'    <child link="{m.body(c).name}"/>',
            f'    {origin(m.body_pos[c], R(m.body_quat[c]))}', f'    <axis xyz="{f(m.jnt_axis[j])}"/>',
            f'    <limit lower="{lo:.6g}" upper="{hi:.6g}" effort="{force:g}" velocity="{MAX_VELOCITY:g}"/>',
            f'    <dynamics damping="{m.dof_damping[d]:.6g}" friction="{m.dof_frictionloss[d]:.6g}"/>', '  </joint>']
out.append('</robot>'); (HERE/"rumi_printed.urdf").write_text("\n".join(out))
print("link masses (kg):", report); print(f"TOTAL {total:.3f} kg  (authors' model: {m.body_mass.sum():.3f} kg; body there: {m.body_mass[1]:.2f} kg)")
