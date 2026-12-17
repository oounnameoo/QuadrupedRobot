"""URDF model, forward/inverse kinematics, named poses and a trot gait for Rumi.

Pure Python (no numpy) so it runs anywhere the controller runs, e.g. a Raspberry Pi.
Conventions follow the URDF exactly (frames, axes, limits); nothing is hard-coded except the
foot contact point, which comes from the authors' rumi.xml (site FL/FR/BL/BR).
"""
from __future__ import annotations

import math
import xml.etree.ElementTree as ET
from dataclasses import dataclass, field
from pathlib import Path

LEGS = ("FL", "FR", "BL", "BR")
PARTS = ("hip", "thigh", "calf")
JOINT_ORDER = tuple(f"{leg}_{part}_joint" for leg in LEGS for part in PARTS)
LEFT_LEGS = ("FL", "BL")
LEG_TITLES = {"FL": "front left", "FR": "front right", "BL": "back left", "BR": "back right"}
FOOT_POINT = (0.20216, 0.0, -0.04446)  # foot sphere centre in every calf frame (rumi.xml)
FOOT_RADIUS = 0.02
STAND_RIGHT = (0.0, 0.45, 0.89)        # (hip, thigh, calf) for right legs; same values as control_rumi.py
G = 9.81
LIMIT_MARGIN = math.radians(3)         # computed poses keep this distance from the URDF joint limits


# ----------------------------------------------------------------------------- 3-D helpers
def _floats(text, default):
    if text is None or not text.strip():
        return tuple(default)
    return tuple(float(v) for v in text.split())


def rpy_matrix(r, p, y):
    """URDF roll-pitch-yaw: R = Rz(y) @ Ry(p) @ Rx(r)."""
    cr, sr, cp, sp, cy, sy = math.cos(r), math.sin(r), math.cos(p), math.sin(p), math.cos(y), math.sin(y)
    return ((cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr),
            (sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr),
            (-sp, cp * sr, cp * cr))


def axis_matrix(axis, a):
    """Rotation by angle a about a unit axis (Rodrigues)."""
    x, y, z = axis
    c, s = math.cos(a), math.sin(a)
    C = 1.0 - c
    return ((c + x * x * C, x * y * C - z * s, x * z * C + y * s),
            (y * x * C + z * s, c + y * y * C, y * z * C - x * s),
            (z * x * C - y * s, z * y * C + x * s, c + z * z * C))


def mm(A, B):
    return tuple(tuple(A[i][0] * B[0][j] + A[i][1] * B[1][j] + A[i][2] * B[2][j] for j in range(3)) for i in range(3))


def mv(A, v):
    return (A[0][0] * v[0] + A[0][1] * v[1] + A[0][2] * v[2],
            A[1][0] * v[0] + A[1][1] * v[1] + A[1][2] * v[2],
            A[2][0] * v[0] + A[2][1] * v[1] + A[2][2] * v[2])


def mT(A):
    return tuple(zip(*A))


def vadd(a, b):
    return (a[0] + b[0], a[1] + b[1], a[2] + b[2])


def vsub(a, b):
    return (a[0] - b[0], a[1] - b[1], a[2] - b[2])


def vnorm(a):
    return math.sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2])


def vcross(a, b):
    return (a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0])


def vdot(a, b):
    return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]


IDENTITY = ((1.0, 0.0, 0.0), (0.0, 1.0, 0.0), (0.0, 0.0, 1.0))


def _solve3(A, b):
    """Solve a 3x3 linear system with Cramer's rule."""
    def det(M):
        return (M[0][0] * (M[1][1] * M[2][2] - M[1][2] * M[2][1])
                - M[0][1] * (M[1][0] * M[2][2] - M[1][2] * M[2][0])
                + M[0][2] * (M[1][0] * M[2][1] - M[1][1] * M[2][0]))
    d = det(A)
    if abs(d) < 1e-18:
        raise ZeroDivisionError("singular matrix")
    out = []
    for c in range(3):
        M = [list(row) for row in A]
        for r in range(3):
            M[r][c] = b[r]
        out.append(det(M) / d)
    return out


# ----------------------------------------------------------------------------- URDF model
@dataclass
class UJoint:
    name: str
    type: str
    parent: str
    child: str
    xyz: tuple = (0.0, 0.0, 0.0)
    rpy: tuple = (0.0, 0.0, 0.0)
    axis: tuple = (1.0, 0.0, 0.0)
    lower: float | None = None
    upper: float | None = None
    effort: float | None = None
    velocity: float | None = None
    damping: float | None = None
    friction: float | None = None
    R: tuple = field(default=IDENTITY, repr=False)

    def __post_init__(self):
        n = vnorm(self.axis) or 1.0
        self.axis = tuple(a / n for a in self.axis)
        self.R = rpy_matrix(*self.rpy)

    @property
    def movable(self):
        return self.type in ("revolute", "continuous", "prismatic")


@dataclass
class ULink:
    name: str
    mass: float = 0.0
    com: tuple = (0.0, 0.0, 0.0)
    meshes: list = field(default_factory=list)
    n_collision: int = 0


class URDFModel:
    def __init__(self, path):
        self.path = Path(path)
        root = ET.parse(self.path).getroot()
        if root.tag != "robot":
            raise ValueError(f"{path}: not a URDF (root element is <{root.tag}>)")
        self.name = root.get("name", "robot")
        self.links: dict[str, ULink] = {}
        self.joints: dict[str, UJoint] = {}
        for el in root.findall("link"):
            link = ULink(el.get("name"))
            inertial = el.find("inertial")
            if inertial is not None:
                m = inertial.find("mass")
                link.mass = float(m.get("value", 0)) if m is not None else 0.0
                o = inertial.find("origin")
                link.com = _floats(o.get("xyz") if o is not None else None, (0, 0, 0))
            for vis in el.findall("visual"):
                mesh = vis.find("geometry/mesh")
                if mesh is not None:
                    link.meshes.append(mesh.get("filename"))
            link.n_collision = len(el.findall("collision"))
            self.links[link.name] = link
        for el in root.findall("joint"):
            o = el.find("origin")
            a = el.find("axis")
            lim = el.find("limit")
            dyn = el.find("dynamics")
            fnum = (lambda node, key: float(node.get(key)) if node is not None and node.get(key) is not None else None)
            j = UJoint(
                name=el.get("name"), type=el.get("type"),
                parent=el.find("parent").get("link"), child=el.find("child").get("link"),
                xyz=_floats(o.get("xyz") if o is not None else None, (0, 0, 0)),
                rpy=_floats(o.get("rpy") if o is not None else None, (0, 0, 0)),
                axis=_floats(a.get("xyz") if a is not None else None, (1, 0, 0)),
                lower=fnum(lim, "lower"), upper=fnum(lim, "upper"),
                effort=fnum(lim, "effort"), velocity=fnum(lim, "velocity"),
                damping=fnum(dyn, "damping"), friction=fnum(dyn, "friction"))
            self.joints[j.name] = j
        self._parent_joint = {j.child: j for j in self.joints.values()}
        roots = [n for n in self.links if n not in self._parent_joint]
        if len(roots) != 1:
            raise ValueError(f"{path}: expected one root link, found {roots}")
        self.root = roots[0]

    @property
    def total_mass(self):
        return sum(link.mass for link in self.links.values())

    def children(self, link):
        return [j for j in self.joints.values() if j.parent == link]

    def chain(self, tip):
        """Joints from the root link down to `tip` link."""
        out = []
        link = tip
        while link in self._parent_joint:
            j = self._parent_joint[link]
            out.append(j)
            link = j.parent
        return list(reversed(out))

    @staticmethod
    def frame(chain, q):
        """Pose (R, p) of the last link of `chain` in the root frame for joint values q (list)."""
        R, p = IDENTITY, (0.0, 0.0, 0.0)
        for j, a in zip(chain, q):
            p = vadd(p, mv(R, j.xyz))
            R = mm(R, j.R)
            if j.type in ("revolute", "continuous"):
                R = mm(R, axis_matrix(j.axis, a))
            elif j.type == "prismatic":
                p = vadd(p, mv(R, tuple(c * a for c in j.axis)))
        return R, p

    def tree_lines(self, note=None):
        """ASCII kinematic tree. note(joint) may return extra text for each joint."""
        lines = [f"{self.root}  [{self.links[self.root].mass:.3f} kg]"]

        def walk(link, prefix):
            kids = self.children(link)
            for i, j in enumerate(kids):
                last = i == len(kids) - 1
                ax = "".join(f"{'+' if v > 0 else '-'}{'XYZ'[k]}" for k, v in enumerate(j.axis) if abs(v) > 1e-9)
                lim = ""
                if j.lower is not None and j.upper is not None:
                    lim = f"[{math.degrees(j.lower):+6.1f}°, {math.degrees(j.upper):+6.1f}°]"
                extra = f"  {note(j)}" if note else ""
                lines.append(f"{prefix}{'└── ' if last else '├── '}{j.name} ({j.type}, axis {ax}) {lim}{extra}")
                child = self.links[j.child]
                lines.append(f"{prefix}{'    ' if last else '│   '}└─> {child.name}  [{child.mass:.3f} kg]")
                walk(j.child, prefix + ("    " if last else "│   ") + "    ")
        walk(self.root, "")
        return lines


# ----------------------------------------------------------------------------- legs and body
class Leg:
    def __init__(self, model: URDFModel, leg: str):
        self.name = leg
        self.model = model
        self.chain = model.chain(f"{leg}_calf")
        names = [j.name for j in self.chain]
        expected = [f"{leg}_{p}_joint" for p in PARTS]
        if names != expected:
            raise ValueError(f"URDF chain to {leg}_calf is {names}, expected {expected}")
        self.joint_names = names
        self.lower = [j.lower if j.lower is not None else -math.pi for j in self.chain]
        self.upper = [j.upper if j.upper is not None else math.pi for j in self.chain]
        self.hip_origin = self.chain[0].xyz

    def foot(self, q):
        R, p = URDFModel.frame(self.chain, q)
        return vadd(p, mv(R, FOOT_POINT))

    def knee(self, q):
        return URDFModel.frame(self.chain, q)[1]

    def clamp(self, q):
        return [min(max(v, lo), hi) for v, lo, hi in zip(q, self.lower, self.upper)]

    def ik(self, target, seed, iters=30, tol=2e-5, damping=1e-3):
        """Damped least-squares IK for the foot point, starting at `seed` (the current pose, so that the
        solution stays continuous). Far targets near the joint limits can trap the search: then it is
        restarted from a few spread-out leg poses. Returns (q, position error in metres)."""
        best = self._ik_from(target, seed, iters, tol, damping)
        if best[1] <= 5 * tol:
            return best
        at = lambda k, f: self.lower[k] + f * (self.upper[k] - self.lower[k])  # noqa: E731
        for f_thigh, f_calf in ((0.5, 0.5), (0.15, 0.85), (0.85, 0.15), (0.15, 0.15), (0.85, 0.85)):
            for hip in (seed[0], at(0, 0.2), at(0, 0.8)):
                cand = self._ik_from(target, [hip, at(1, f_thigh), at(2, f_calf)], iters * 2, tol, damping)
                if cand[1] < best[1]:
                    best = cand
                if best[1] <= 5 * tol:
                    return best
        return best

    def _ik_from(self, target, seed, iters, tol, damping):
        q = self.clamp(list(seed))
        err = float("inf")
        h = 1e-6
        for _ in range(iters):
            f = self.foot(q)
            e = vsub(target, f)
            err = vnorm(e)
            if err < tol:
                break
            cols = []
            for k in range(3):
                qk = list(q)
                qk[k] += h
                cols.append(tuple((a - b) / h for a, b in zip(self.foot(qk), f)))
            J = tuple(tuple(cols[c][r] for c in range(3)) for r in range(3))  # 3x3, rows = xyz
            JJt = mm(J, mT(J))
            A = tuple(tuple(JJt[r][c] + (damping * damping if r == c else 0.0) for c in range(3)) for r in range(3))
            try:
                y = _solve3(A, e)
            except ZeroDivisionError:
                break
            dq = mv(mT(J), y)
            scale = min(1.0, 0.3 / max(1e-12, max(abs(v) for v in dq)))
            q = self.clamp([v + scale * d for v, d in zip(q, dq)])
        return q, vnorm(vsub(target, self.foot(q)))


def mirrored(hip, thigh, calf):
    """Joint dict for a symmetric pose given right-leg values. Left legs negate thigh and calf
    (their URDF axes are mirrored); the hip keeps its sign (+ = foot outwards on both sides)."""
    q = {}
    for leg in LEGS:
        s = -1.0 if leg in LEFT_LEGS else 1.0
        q[f"{leg}_hip_joint"] = hip
        q[f"{leg}_thigh_joint"] = s * thigh
        q[f"{leg}_calf_joint"] = s * calf
    return q


class QuadrupedKinematics:
    """Legs, named poses and statics of the robot.

    The stand pose is balanced: all four feet sit at the stand height of control_rumi.py, moved
    forwards/backwards together until the centre of mass (URDF masses) is over the middle of the feet, so
    each leg carries a quarter of the weight. The original stand has the centre of mass about 5 cm behind
    the middle of the feet: there the back calves hold twice the torque of the front ones.
    balance=False keeps the original stand."""

    def __init__(self, model: URDFModel, balance=True):
        self.model = model
        self.legs = {leg: Leg(model, leg) for leg in LEGS}
        hips = [self.legs[leg].hip_origin for leg in LEGS]
        self.center = (sum(h[0] for h in hips) / 4, sum(h[1] for h in hips) / 4, 0.0)
        self._subtree = {}
        for j in model.joints.values():
            todo, links = [j.child], []
            while todo:
                link = todo.pop()
                links.append(link)
                todo += [c.child for c in model.children(link)]
            self._subtree[j.name] = links
        self.original_stand_q = mirrored(*STAND_RIGHT)
        original_feet = self.feet(self.original_stand_q)
        self.stand_height = -sum(f[2] for f in original_feet.values()) / 4 + FOOT_RADIUS
        self.balance_shift = None           # how far the feet were moved forwards (m) to balance the stand
        self.stand_q = self.original_stand_q
        if balance:
            found = self._balanced_stand(original_feet)
            if found:
                self.stand_q, self.balance_shift = found
        self.stand_feet = self.feet(self.stand_q)
        self.rest_drop = 0.0                # how much lower than the stand the 'rest' pose is (m)
        self.rest_path = []                 # lie-down path: stand ... rest, 1 cm apart
        self.poses = self._named_poses()

    @staticmethod
    def leg_q(q, leg):
        return [q[f"{leg}_{p}_joint"] for p in PARTS]

    def feet(self, q):
        return {leg: self.legs[leg].foot(self.leg_q(q, leg)) for leg in LEGS}

    def within_limits(self, q, margin=LIMIT_MARGIN):
        return all(lo + margin <= v <= hi - margin
                   for leg in LEGS for v, lo, hi in zip(self.leg_q(q, leg), self.legs[leg].lower, self.legs[leg].upper))

    # ------------------------------------------------------------------ statics
    def static_load(self, q):
        """Static load in pose q, standing on flat ground on all four feet, from the URDF masses.

        Returns com (body frame), com_offset (m, forwards and to the left of the middle of the feet, on the
        floor), margin (m, distance from the centre of mass to the nearest edge of the support polygon;
        negative = the robot tips over), force (N per foot) and torque (N·m per joint: what its motor must
        hold, sign of the joint angle). The share of each foot is the minimum-norm one, exact when the
        footprint is a symmetric rectangle. The floor is the plane through the feet, so tilted body poses
        are handled too."""
        model = self.model
        coms = {}
        for name, link in model.links.items():
            chain = model.chain(name)
            R, p = URDFModel.frame(chain, [q.get(j.name, 0.0) for j in chain])
            coms[name] = vadd(p, mv(R, link.com))
        M = model.total_mass
        com = tuple(sum(model.links[n].mass * c[k] for n, c in coms.items()) / M for k in range(3))
        feet = self.feet(q)
        # floor normal from the diagonals (FL-BR, FR-BL), pointing from the floor up to the body
        n = vcross(vsub(feet["FL"], feet["BR"]), vsub(feet["FR"], feet["BL"]))
        n = tuple(c / (vnorm(n) or 1.0) for c in n)
        if n[2] < 0:
            n = tuple(-c for c in n)
        e1 = vsub((1.0, 0.0, 0.0), tuple(n[0] * c for c in n))           # forwards, along the floor
        e1 = tuple(c / (vnorm(e1) or 1.0) for c in e1)
        e2 = vcross(n, e1)                                                # to the left, along the floor
        mid = tuple(sum(f[k] for f in feet.values()) / 4 for k in range(3))
        uv = {leg: (vdot(vsub(f, com), e1), vdot(vsub(f, com), e2)) for leg, f in feet.items()}
        W = M * G
        A = ([1.0] * 4, [uv[leg][0] for leg in LEGS], [uv[leg][1] for leg in LEGS])
        AAt = tuple(tuple(sum(a * b for a, b in zip(A[i], A[k])) for k in range(3)) for i in range(3))
        try:
            y = _solve3(AAt, (W, 0.0, 0.0))
        except ZeroDivisionError:
            y = (W / 4, 0.0, 0.0)
        force = {leg: sum(A[k][i] * y[k] for k in range(3)) for i, leg in enumerate(LEGS)}
        torque = {}
        for leg in LEGS:
            R, p = IDENTITY, (0.0, 0.0, 0.0)
            for j, a in zip(self.legs[leg].chain, self.leg_q(q, leg)):
                p = vadd(p, mv(R, j.xyz))
                R = mm(R, j.R)
                axis = mv(R, j.axis)
                moment = vcross(vsub(feet[leg], p), tuple(force[leg] * c for c in n))        # the floor pushes
                for link in self._subtree[j.name]:                                           # the leg hangs
                    w = model.links[link].mass * G
                    moment = vadd(moment, vcross(vsub(coms[link], p), tuple(-w * c for c in n)))
                torque[j.name] = -vdot(axis, moment)
                R = mm(R, axis_matrix(j.axis, a))
        ring = [uv[leg] for leg in ("FL", "BL", "BR", "FR")]                 # support polygon, around
        area = sum(ring[i - 1][0] * ring[i][1] - ring[i][0] * ring[i - 1][1] for i in range(4))   # > 0: CCW
        margin = float("inf")
        for i in range(4):
            (ax, ay), (bx, by) = ring[i - 1], ring[i]
            length = math.hypot(bx - ax, by - ay) or 1.0
            margin = min(margin, math.copysign(1.0, area) * (ax * by - ay * bx) / length)  # COM is at (0, 0)
        return {"com": com, "com_offset": (vdot(vsub(com, mid), e1), vdot(vsub(com, mid), e2)), "margin": margin,
                "force": force, "torque": torque}

    def load_table(self):
        """Static load of every named pose and of the original (unbalanced) stand, for the UI and CLI."""
        rows = []
        for name, q in [("stand (original)", self.original_stand_q)] + list(self.poses.items()):
            s = self.static_load(q)
            top = max(s["torque"], key=lambda k: abs(s["torque"][k]))
            rows.append({"pose": name, "com_offset_mm": round(1000 * s["com_offset"][0], 1) + 0.0,   # no "-0"
                         "margin_mm": round(1000 * s["margin"], 1),
                         "force": {leg: round(v, 2) for leg, v in s["force"].items()},
                         "torque": {k: round(v, 3) for k, v in s["torque"].items()},
                         "max_joint": top, "max_torque": round(abs(s["torque"][top]), 3)})
        return rows

    def _mirrored_ik(self, targets, seed):
        """IK of the right legs (FR, BR) and their mirror image on the left, so a symmetric pose stays exactly
        symmetric. Returns (q, worst error in metres)."""
        q, worst = {}, 0.0
        for right, left in (("FR", "FL"), ("BR", "BL")):
            ql, err = self.legs[right].ik(targets[right], self.leg_q(seed, right))
            worst = max(worst, err)
            for p, v in zip(PARTS, ql):
                q[f"{right}_{p}_joint"] = v
                q[f"{left}_{p}_joint"] = v if p == "hip" else -v
        return q, worst

    def _shifted(self, feet, dx=0.0, dz=0.0, seed=None):
        """Symmetric pose with every foot moved by (dx, 0, dz) from `feet` (body frame)."""
        targets = {leg: (feet[leg][0] + dx, feet[leg][1], feet[leg][2] + dz) for leg in ("FR", "BR")}
        return self._mirrored_ik(targets, seed or self.original_stand_q)

    def _balanced_stand(self, feet):
        """Secant search for the common forwards shift of the feet that puts the centre of mass over the middle
        of the feet. Returns (q, shift) or None (then the original stand is kept)."""
        def offset(dx):
            q, err = self._shifted(feet, dx)
            return (self.static_load(q)["com_offset"][0] if err < 5e-4 else None), q
        xs = [0.0, -0.05]
        res = [offset(x) for x in xs]
        for _ in range(12):
            (f0, _), (f1, q) = res[-2], res[-1]
            if f0 is None or f1 is None or f1 == f0:
                return None
            if abs(f1) < 2e-4:
                return (q, xs[-1]) if self.within_limits(q) else None
            x = xs[-1] - f1 * (xs[-1] - xs[-2]) / (f1 - f0)
            if abs(x) > 0.15:
                return None
            xs.append(x)
            res.append(offset(x))
        return None

    def _rest_path(self, step=0.01, max_drop=0.25):
        """Body lowered in steps from the stand, feet kept on the stand footprint (joint-limit margin kept), as
        low as the legs allow: the path of a lie-down. Returns ([stand, 1 cm lower, ..., lowest], drop)."""
        path, drop = [self.stand_q], 0.0
        while drop + step <= max_drop + 1e-9:
            cand, err = self._shifted(self.stand_feet, 0.0, drop + step, seed=path[-1])
            if err > 5e-4 or not self.within_limits(cand):
                break
            path.append(cand)
            drop += step
        return path, drop

    def solve_feet(self, targets, seed=None):
        """IK for all four feet (body frame). Returns (q dict, worst error in metres)."""
        seed = seed or self.stand_q
        q, worst = {}, 0.0
        for leg in LEGS:
            ql, err = self.legs[leg].ik(targets[leg], self.leg_q(seed, leg))
            worst = max(worst, err)
            for p, v in zip(PARTS, ql):
                q[f"{leg}_{p}_joint"] = v
        return q, worst

    def body_pose(self, x=0.0, y=0.0, z=0.0, roll=0.0, pitch=0.0, yaw=0.0, feet=None, seed=None):
        """Joint angles that move the body by (x, y, z, roll, pitch, yaw) about its centre while the
        feet stay where they are (default: the stand footprint). Returns (q, worst IK error)."""
        feet = feet or self.stand_feet
        RT = mT(rpy_matrix(roll, pitch, yaw))
        c, t = self.center, (x, y, z)
        targets = {leg: vadd(c, mv(RT, vsub(vsub(feet[leg], c), t))) for leg in LEGS}
        return self.solve_feet(targets, seed)

    def _named_poses(self):
        poses = {"zero": {n: 0.0 for n in JOINT_ORDER}, "stand": dict(self.stand_q)}
        candidates = {
            "crouch": dict(z=-0.08),
            "tall": dict(z=+0.03),
        }
        for name, kw in candidates.items():
            q, err = self.body_pose(**kw)
            if err < 2e-3:
                poses[name] = q
        sit_feet = {leg: (f[0], f[1], f[2] + (0.11 if leg in ("BL", "BR") else 0.0))
                    for leg, f in self.stand_feet.items()}
        q, err = self.solve_feet(sit_feet)
        if err < 2e-3:
            poses["sit"] = q
        poses["wide"] = {n: (0.18 if n.endswith("_hip_joint") else v) for n, v in self.stand_q.items()}
        path, drop = self._rest_path()
        if drop >= 0.03:
            poses["rest"], self.rest_path, self.rest_drop = path[-1], path, drop
        return poses

    def describe_positive(self, joint, q=None, delta=0.2):
        """Plain-words description of what a positive move of `joint` does to its foot."""
        leg = joint[:2]
        q = dict(q or self.poses["zero"])
        f0 = self.legs[leg].foot(self.leg_q(q, leg))
        q[joint] = q[joint] + delta
        f1 = self.legs[leg].foot(self.leg_q(q, leg))
        d = vsub(f1, f0)
        out_sign = 1.0 if leg in LEFT_LEGS else -1.0
        words = [(abs(d[0]), "forward" if d[0] > 0 else "backward"),
                 (abs(d[1]), "outward" if d[1] * out_sign > 0 else "inward"),
                 (abs(d[2]), "up" if d[2] > 0 else "down")]
        words.sort(reverse=True)
        main = [w for m, w in words if m > 0.35 * words[0][0]]
        return "foot moves " + " and ".join(main[:2])


# ----------------------------------------------------------------------------- gait
class TrotGait:
    """Open-loop diagonal trot (FL+BR swing together, then FR+BL), foot paths in the body frame.

    Experimental: no balance feedback. Start from the stand pose on a flat floor."""

    PHASE = {"FL": 0.0, "BR": 0.0, "FR": 0.5, "BL": 0.5}

    def __init__(self, kin: QuadrupedKinematics, period=0.5, duty=0.5, step_height=0.04, z=0.0):
        self.kin = kin
        self.period = period
        self.duty = duty
        self.step_height = step_height
        self.z = z
        self.seed = dict(kin.stand_q)

    def feet_at(self, t, vx=0.0, vy=0.0, wz=0.0, amp=1.0):
        out = {}
        c = self.kin.center
        Ts = self.duty * self.period
        for leg, F in self.kin.stand_feet.items():
            phase = (t / self.period + self.PHASE[leg]) % 1.0
            rx, ry = F[0] - c[0], F[1] - c[1]
            sx = (vx - wz * ry) * Ts * amp
            sy = (vy + wz * rx) * Ts * amp
            if phase < self.duty:                       # stance: foot sweeps backwards under the body
                s = phase / self.duty
                k, dz = 0.5 - s, 0.0
            else:                                       # swing: foot lifts and moves forwards
                s = (phase - self.duty) / (1.0 - self.duty)
                w = 0.5 - 0.5 * math.cos(math.pi * s)
                k, dz = -0.5 + w, self.step_height * amp * math.sin(math.pi * s)
            out[leg] = (F[0] + k * sx, F[1] + k * sy, F[2] - self.z + dz)
        return out

    def q_at(self, t, vx=0.0, vy=0.0, wz=0.0, amp=1.0):
        q, err = self.kin.solve_feet(self.feet_at(t, vx, vy, wz, amp), self.seed)
        self.seed = q
        return q, err
