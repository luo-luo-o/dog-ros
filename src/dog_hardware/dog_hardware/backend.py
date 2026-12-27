"""实物后端的标定转换、关节目标下发、IK 及舵机驱动边界。"""

from typing import Protocol, Sequence

from dog_controller.calibration import Calibration
from dog_controller.controller import normalize_joint_targets
from dog_controller.interfaces import FootTargets, JointTargets, RobotObservation


class InverseKinematics(Protocol):
    """将机体坐标系足端目标转换成模型关节角。"""

    def solve(self, targets: FootTargets) -> JointTargets: ...


class ServoDriver(Protocol):
    """将标准关节目标和观测接到待定舵机及 IMU 协议。"""

    def read(self) -> RobotObservation: ...

    def write(self, targets: JointTargets) -> None: ...


class HardwareBackend:
    """实物执行端：支持关节目标（与仿真共用策略接口）及可选足端目标。"""

    def __init__(
        self,
        ik: InverseKinematics | None = None,
        driver: ServoDriver | None = None,
        calibration: Calibration | None = None,
    ):
        self.ik = ik
        self.driver = driver
        self.calibration = calibration or Calibration.load()

    def read(self) -> RobotObservation:
        if self.driver is None:
            raise NotImplementedError("Hardware observations require servo and IMU integration")
        return self.driver.read()

    def to_servo_units(
        self,
        targets: JointTargets,
        *,
        require_safe_limits: bool = False,
    ) -> tuple[int, ...]:
        """按控制层标定表（含小腿 −74.5° 零点偏置）将模型弧度转换为 12 个舵机位置 unit。"""
        normalized = normalize_joint_targets(targets)
        return self.calibration.model_rad_to_units(
            normalized.position,
            clip=True,
            require_safe_limits=require_safe_limits,
        )

    def plan_stand_transition(self, home_rad: Sequence[float], steps: int = 50) -> list[JointTargets]:
        """生成从实物跪姿零位（500 unit）平滑过渡到训练站姿 HOME 的关节轨迹。"""
        return self.calibration.plan_kneel_to_pose(home_rad, steps=steps)

    def write_joints(self, targets: JointTargets) -> None:
        normalized = normalize_joint_targets(targets)
        if self.driver is None:
            raise NotImplementedError("Hardware servo driver is pending; cannot send joint targets")
        self.driver.write(normalized)

    def write_feet(self, targets: FootTargets) -> None:
        if self.ik is None or self.driver is None:
            raise NotImplementedError("Hardware IK, calibration and servo driver are pending")
        self.driver.write(normalize_joint_targets(self.ik.solve(targets)))
