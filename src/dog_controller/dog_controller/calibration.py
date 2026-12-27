"""控制层实物标定：处理训练零点（URDF）与实物零点（500 unit）之间的偏置与限位换算。"""

import csv
import json
import math
from dataclasses import dataclass
from pathlib import Path
from typing import Sequence

from .config import JOINT_NAMES
from .interfaces import JointTargets

SERVO_MIN_UNIT = 0
SERVO_MAX_UNIT = 1000


def _optional_int(value: str | None) -> int | None:
    if value is None or not value.strip():
        return None
    return int(value.strip())


@dataclass(frozen=True)
class JointCalibration:
    joint_name: str
    axis: str
    servo_id: int
    model_sign: int
    reference_unit: int
    reference_deg: float
    model_offset_deg: float
    mechanical_min_unit: int | None
    mechanical_max_unit: int | None
    safe_min_unit: int | None
    safe_max_unit: int | None

    @property
    def active_unit_limits(self) -> tuple[int, int] | None:
        if self.safe_min_unit is not None and self.safe_max_unit is not None:
            return (self.safe_min_unit, self.safe_max_unit)
        if self.mechanical_min_unit is not None and self.mechanical_max_unit is not None:
            return (self.mechanical_min_unit, self.mechanical_max_unit)
        return None


class Calibration:
    def __init__(self, joints: tuple[JointCalibration, ...], angle_scale_deg_per_unit: float):
        if len(joints) != len(JOINT_NAMES) or tuple(j.joint_name for j in joints) != JOINT_NAMES:
            raise ValueError("Calibration table must match canonical JOINT_NAMES order")
        if not math.isfinite(angle_scale_deg_per_unit) or angle_scale_deg_per_unit <= 0:
            raise ValueError("Invalid angle_scale_deg_per_unit")
        for joint in joints:
            if joint.model_sign not in (-1, 1):
                raise ValueError(f"Invalid model_sign for {joint.joint_name}")
        self.joints = joints
        self.angle_scale_deg_per_unit = float(angle_scale_deg_per_unit)

    @classmethod
    def load(
        cls,
        joints_path: Path | None = None,
        parameters_path: Path | None = None,
    ) -> "Calibration":
        base = Path(__file__).resolve().parent
        joints_file = joints_path or (base / "htd45h_joints.csv")
        params_file = parameters_path or (base / "htd45h_parameters.json")
        params = json.loads(params_file.read_text(encoding="utf-8"))
        scale = float(params["angle_scale_deg_per_unit"])
        rows = []
        with joints_file.open(encoding="utf-8") as stream:
            for row in csv.DictReader(stream):
                rows.append(JointCalibration(
                    joint_name=row["joint_name"],
                    axis=row["axis"],
                    servo_id=int(row["servo_id"]),
                    model_sign=int(row["model_sign"]),
                    reference_unit=int(row["reference_unit"]),
                    reference_deg=float(row["reference_deg"]),
                    model_offset_deg=float(row["model_offset_deg"]),
                    mechanical_min_unit=_optional_int(row.get("mechanical_min_unit")),
                    mechanical_max_unit=_optional_int(row.get("mechanical_max_unit")),
                    safe_min_unit=_optional_int(row.get("safe_min_unit")),
                    safe_max_unit=_optional_int(row.get("safe_max_unit")),
                ))
        return cls(tuple(rows), scale)

    @property
    def servo_ids(self) -> tuple[int, ...]:
        return tuple(j.servo_id for j in self.joints)

    @property
    def has_safe_limits(self) -> bool:
        return all(j.safe_min_unit is not None and j.safe_max_unit is not None for j in self.joints)

    def model_rad_to_units(
        self,
        positions_rad: Sequence[float],
        *,
        clip: bool = True,
        require_safe_limits: bool = False,
    ) -> tuple[int, ...]:
        """将 URDF/策略模型关节角（rad）转换为 12 个舵机整数位置（unit）。"""
        if len(positions_rad) != len(self.joints):
            raise ValueError("Expected 12 joint angles in radians")
        if require_safe_limits and not self.has_safe_limits:
            raise ValueError("Hardware safe joint limits are not configured in joints.csv")
        units = []
        for q_rad, joint in zip(positions_rad, self.joints):
            if not math.isfinite(q_rad):
                raise ValueError(f"Non-finite target angle for {joint.joint_name}")
            joint_deg = math.degrees(q_rad) - joint.model_offset_deg - joint.reference_deg
            motor_deg = joint.model_sign * joint_deg
            unit = round(joint.reference_unit + motor_deg / self.angle_scale_deg_per_unit)
            if clip:
                bounds = joint.active_unit_limits or (SERVO_MIN_UNIT, SERVO_MAX_UNIT)
                unit = max(bounds[0], min(bounds[1], unit))
            units.append(int(unit))
        return tuple(units)

    def units_to_model_rad(self, units: Sequence[float]) -> tuple[float, ...]:
        """将 12 个舵机位置（unit）转换为 URDF/策略模型关节角（rad）。"""
        if len(units) != len(self.joints):
            raise ValueError("Expected 12 servo unit readings")
        angles = []
        for unit, joint in zip(units, self.joints):
            if not math.isfinite(unit):
                raise ValueError(f"Non-finite servo unit for {joint.joint_name}")
            motor_deg = (unit - joint.reference_unit) * self.angle_scale_deg_per_unit
            joint_deg = joint.model_sign * motor_deg + joint.reference_deg
            angles.append(math.radians(joint.model_offset_deg + joint_deg))
        return tuple(angles)

    def kneeling_rad(self) -> tuple[float, ...]:
        """返回实物跪姿零位（12 个舵机均为 reference_unit=500）对应的 URDF 模型角。"""
        return self.units_to_model_rad([j.reference_unit for j in self.joints])

    def safe_limits_rad(self) -> tuple[tuple[float, float] | None, ...]:
        """将已填写的舵机安全限位换算为 URDF 弧度范围；未填写项返回 None。"""
        result = []
        for joint in self.joints:
            bounds = joint.active_unit_limits
            if bounds is None:
                result.append(None)
                continue
            a = math.radians(
                joint.model_offset_deg + joint.reference_deg
                + joint.model_sign * (bounds[0] - joint.reference_unit) * self.angle_scale_deg_per_unit
            )
            b = math.radians(
                joint.model_offset_deg + joint.reference_deg
                + joint.model_sign * (bounds[1] - joint.reference_unit) * self.angle_scale_deg_per_unit
            )
            result.append((min(a, b), max(a, b)))
        return tuple(result)

    def plan_kneel_to_pose(self, target_rad: Sequence[float], steps: int = 50) -> list[JointTargets]:
        """生成从实物跪姿零位（500 unit）平滑过渡到目标模型姿态（如训练 HOME）的关节轨迹。"""
        if steps < 1:
            raise ValueError("steps must be >= 1")
        if len(target_rad) != len(self.joints) or not all(map(math.isfinite, target_rad)):
            raise ValueError("target_rad must contain 12 finite angles")
        start = self.kneeling_rad()
        trajectory = []
        for step in range(1, steps + 1):
            alpha = 0.5 * (1.0 - math.cos(math.pi * step / steps))
            pos = tuple(s + alpha * (t - s) for s, t in zip(start, target_rad))
            trajectory.append(JointTargets(JOINT_NAMES, pos))
        return trajectory
