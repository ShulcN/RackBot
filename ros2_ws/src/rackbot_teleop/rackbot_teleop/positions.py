"""Joint ordering, calibrated limits and compatibility with the standalone gamepad poses."""

from dataclasses import dataclass
import hashlib
import json
import math
from pathlib import Path
from tempfile import NamedTemporaryFile
import xml.etree.ElementTree as ET


ARM = ("shoulder_pan", "shoulder_lift", "elbow_flex", "wrist_flex", "wrist_roll")
JOINTS = (*ARM, "gripper")
POSE_NAMES = ("home", "vertical", "bent")
TICKS_TO_RAD = math.tau / 4095
URDF_MARGIN = 0.03  # Matches the pinned SO101SystemHardware centered mapping.


@dataclass(frozen=True)
class Joint:
    lower: float
    upper: float
    zero: float
    units_per_tick: float

    def position(self, ticks: int) -> float:
        return (ticks - self.zero) * self.units_per_tick

    def ticks(self, position: float) -> int:
        return round(position / self.units_per_tick + self.zero)

    def contains(self, position: float, tolerance: float = 0.0) -> bool:
        return self.lower - tolerance <= position <= self.upper + tolerance

    def clip(self, position: float) -> float:
        return max(self.lower, min(self.upper, position))


def joint_model(description: str, calibration_file: str) -> tuple[dict[str, Joint], str]:
    root = ET.fromstring(description)
    raw = Path(calibration_file).read_bytes() if calibration_file else b""
    cal = json.loads(raw) if raw else {}
    fingerprint = hashlib.sha256(raw).hexdigest() if raw else "mock"
    result = {}
    for motor_id, name in enumerate(JOINTS, 1):
        limit = root.find(f"./joint[@name='{name}']/limit")
        if limit is None or (raw and name not in cal):
            raise ValueError(f"Missing URDF limit or calibration for {name}")
        lo, hi = float(limit.attrib["lower"]), float(limit.attrib["upper"])
        motor = cal.get(name, {"id": motor_id, "range_min": 0, "range_max": 4095, "drive_mode": 0})
        first, last, reverse = motor["range_min"], motor["range_max"], motor["drive_mode"]
        if motor["id"] != motor_id or not 0 <= first < last <= 4095 or reverse not in (0, 1):
            raise ValueError(f"Invalid motor ID or range for {name}")
        if name == "gripper":
            # The vendor maps the gripper's full tick span onto command-interface limits.
            command = root.find(f"./ros2_control/joint[@name='{name}']/command_interface[@name='position']")
            if command is None:
                raise ValueError("Missing gripper position command interface")
            params = {param.attrib["name"]: float(param.text) for param in command.findall("param")}
            step = (params["max"] - params["min"]) / (last - first) * (-1 if reverse else 1)
            zero = (last if reverse else first) - params["min"] / step
        else:
            step = TICKS_TO_RAD * (-1 if reverse else 1)
            zero = (first + last) / 2
            lo, hi = lo + URDF_MARGIN, hi - URDF_MARGIN
        a, b = sorted(((first - zero) * step, (last - zero) * step))
        lower, upper = max(lo, a), min(hi, b)
        if lower >= upper:
            raise ValueError(f"No usable position range for {name}")
        result[name] = Joint(lower, upper, zero, step)
    return result, fingerprint


def load_poses(path: Path, fingerprint: str, joints: dict[str, Joint]) -> dict[str, dict[str, int]]:
    if not path.exists():
        return {}
    data = json.loads(path.read_text())
    if data["calibration"] != fingerprint:
        raise ValueError(f"Calibration does not match {path}")
    poses = data["poses"]
    for label, pose in poses.items():
        if label not in POSE_NAMES or set(pose) != set(ARM) or any(
            type(ticks) is not int or not joints[name].contains(joints[name].position(ticks), TICKS_TO_RAD / 2)
            for name, ticks in pose.items()
        ):
            raise ValueError(f"{label!r} exceeds the ROS 2 joint limits in {path}")
    return poses


def save_poses(path: Path, fingerprint: str, poses: dict[str, dict[str, int]]) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    with NamedTemporaryFile(mode="w", dir=path.parent, delete=False) as temp:
        json.dump({"calibration": fingerprint, "poses": poses}, temp, indent=2)
        temp.write("\n")
    Path(temp.name).replace(path)
