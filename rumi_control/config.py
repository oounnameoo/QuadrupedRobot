"""Robot description = URDF (kinematics, limits) + assign_motor.yaml (motor IDs) + joint_mapping.json (calibration).

assign_motor.yaml is the source of truth for motor IDs.  joint_mapping.json holds the calibration
(zero offset, direction, gear ratio) and is rewritten (with a backup) when you save a calibration.
"""
from __future__ import annotations

import json
import re
import shutil
import time
from dataclasses import dataclass, field
from pathlib import Path

from .kinematics import JOINT_ORDER, LEGS, PARTS, URDFModel

ROOT = Path(__file__).resolve().parent.parent
URDF_DIR = ROOT / "URDF"
DEFAULT_URDF = URDF_DIR / "rumi_printed.urdf"
DEFAULT_IDS = ROOT / "assign_motor.yaml"
DEFAULT_CALIB = URDF_DIR / "joint_mapping.json"

_LEG_WORDS = {
    "FL": ("left_front", "front_left", "fl", "lf"),
    "FR": ("right_front", "front_right", "fr", "rf"),
    "BL": ("left_back", "back_left", "left_rear", "rear_left", "bl", "lb", "rl", "lr"),
    "BR": ("right_back", "back_right", "right_rear", "rear_right", "br", "rb", "rr"),
}
LEG_ALIASES = {w: code for code, words in _LEG_WORDS.items() for w in words}
PART_ALIASES = {"hip": "hip", "abad": "hip", "hip_roll": "hip",
                "thigh": "thigh", "upper_leg": "thigh", "hip_pitch": "thigh",
                "calf": "calf", "knee": "calf", "lower_leg": "calf", "shin": "calf"}


class ConfigError(ValueError):
    pass


def _norm(word):
    return re.sub(r"[\s\-]+", "_", str(word).strip().lower())


def load_motor_ids(path) -> dict[str, int]:
    """Read assign_motor.yaml -> {joint name: Dynamixel ID}.

    Accepts real YAML (needs PyYAML) and the JSON-like style with trailing commas the file uses now."""
    text = Path(path).read_text(encoding="utf-8")
    data, first_error = None, None
    try:
        import yaml  # optional
        data = yaml.safe_load(text)
    except ImportError:
        pass
    except Exception as e:  # not valid YAML: try the JSON reading below
        first_error = e
    if data is None:
        try:
            data = json.loads(re.sub(r",(\s*[}\]])", r"\1", text))
        except json.JSONDecodeError as e:
            raise ConfigError(f"cannot parse {path}: {first_error or e}  (pip install pyyaml for full YAML)") from e
    entries = data.get("motor", data.get("motors")) if isinstance(data, dict) else data
    if not isinstance(entries, list):
        raise ConfigError(f"{path}: expected a list under 'motor:'")
    ids: dict[str, int] = {}
    for entry in entries:
        if not isinstance(entry, dict) or "name" not in entry:
            raise ConfigError(f"{path}: each motor entry needs a 'name' (got {entry!r})")
        leg = LEG_ALIASES.get(_norm(entry["name"]))
        if leg is None:
            raise ConfigError(f"{path}: unknown leg name {entry['name']!r}; use right_front, left_front, right_back, left_back")
        for key, value in entry.items():
            if key == "name":
                continue
            part = PART_ALIASES.get(_norm(key))
            if part is None:
                raise ConfigError(f"{path}: unknown joint {key!r} in {entry['name']}; use hip, thigh, calf")
            ids[f"{leg}_{part}_joint"] = int(value)
    missing = [j for j in JOINT_ORDER if j not in ids]
    if missing:
        raise ConfigError(f"{path}: no motor ID for {', '.join(missing)}")
    seen: dict[int, str] = {}
    for joint, dxl_id in ids.items():
        if not 0 <= dxl_id <= 252:
            raise ConfigError(f"{path}: ID {dxl_id} of {joint} is outside 0..252")
        if dxl_id in seen:
            raise ConfigError(f"{path}: ID {dxl_id} is used by both {seen[dxl_id]} and {joint}")
        seen[dxl_id] = joint
    return {j: ids[j] for j in JOINT_ORDER}


@dataclass
class JointCal:
    joint: str
    dxl_id: int
    zero_deg: float = 180.0   # motor reading (0..360°, 4096 counts) when the joint is at 0 rad in the URDF
    direction: int = 1        # +1: motor counts up when the joint angle goes up, -1: opposite
    gear_ratio: float = 1.0   # motor turns per joint turn
    calibrated: bool = False

    @property
    def zero_raw(self) -> float:
        return self.zero_deg * 4096.0 / 360.0

    def to_json(self):
        return {"joint": self.joint, "dxl_id": self.dxl_id, "zero_deg": round(self.zero_deg, 3),
                "direction": self.direction, "gear_ratio": self.gear_ratio, "calibrated": self.calibrated}


def load_calibration(path, ids) -> tuple[dict[str, JointCal], list[str]]:
    warnings: list[str] = []
    raw = {}
    path = Path(path)
    if path.exists():
        raw = json.loads(path.read_text(encoding="utf-8"))
    else:
        warnings.append(f"{path.name} not found: all joints start uncalibrated")
    cal = {}
    for joint in JOINT_ORDER:
        entry = raw.get(joint, {})
        c = JointCal(joint=joint, dxl_id=ids[joint],
                     zero_deg=float(entry.get("zero_deg", 180.0)) % 360.0,
                     direction=-1 if int(entry.get("direction", 1)) < 0 else 1,
                     gear_ratio=float(entry.get("gear_ratio", 1.0)) or 1.0,
                     calibrated=bool(entry.get("calibrated", False)))
        if entry and "dxl_id" in entry and int(entry["dxl_id"]) != ids[joint]:
            warnings.append(f"{joint}: joint_mapping.json says ID {entry['dxl_id']} but assign_motor.yaml says "
                            f"{ids[joint]}; using {ids[joint]} (saved on next calibration save)")
        if entry and not c.calibrated:
            warnings.append(f"{joint}: not calibrated")
        cal[joint] = c
    return cal, warnings


def save_calibration(path, cal: dict[str, JointCal]) -> Path | None:
    """Write joint_mapping.json (same format as before). The previous file goes to calib_backups/."""
    path = Path(path)
    backup = None
    if path.exists():
        folder = path.parent / "calib_backups"
        folder.mkdir(exist_ok=True)
        backup = folder / f"{path.stem}.{time.strftime('%Y%m%d-%H%M%S')}.json"
        shutil.copy2(path, backup)
    data = {j: cal[j].to_json() for j in JOINT_ORDER}
    tmp = path.with_suffix(".tmp")
    tmp.write_text(json.dumps(data, indent=2) + "\n", encoding="utf-8")
    tmp.replace(path)
    return backup


@dataclass
class RobotConfig:
    urdf_path: Path
    ids_path: Path
    calib_path: Path
    urdf: URDFModel
    ids: dict
    cal: dict
    warnings: list = field(default_factory=list)

    @classmethod
    def load(cls, urdf=None, ids=None, calib=None):
        urdf_path = Path(urdf or DEFAULT_URDF)
        ids_path = Path(ids or DEFAULT_IDS)
        calib_path = Path(calib or DEFAULT_CALIB)
        model = URDFModel(urdf_path)
        missing = [j for j in JOINT_ORDER if j not in model.joints]
        if missing:
            raise ConfigError(f"{urdf_path.name} has no joint(s) {', '.join(missing)}")
        motor_ids = load_motor_ids(ids_path)
        cal, warnings = load_calibration(calib_path, motor_ids)
        return cls(urdf_path, ids_path, calib_path, model, motor_ids, cal, warnings)

    def reload_calibration(self):
        self.cal, self.warnings = load_calibration(self.calib_path, self.ids)
        return self.cal


__all__ = ["ROOT", "URDF_DIR", "DEFAULT_URDF", "DEFAULT_IDS", "DEFAULT_CALIB", "LEGS", "PARTS", "JOINT_ORDER",
           "ConfigError", "JointCal", "RobotConfig", "load_motor_ids", "load_calibration", "save_calibration"]
