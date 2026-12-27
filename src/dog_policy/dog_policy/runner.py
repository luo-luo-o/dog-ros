"""与执行后端解耦的策略推理会话（支持片段回放与速度遥控）。"""

from math import atan2, pi, remainder

import numpy as np

from dog_controller.config import TELEOP_HEADING_GAIN, TELEOP_YAW_DEADBAND
from dog_controller.interfaces import JointTargets, RobotObservation
from dog_controller.kinematics import DogGeometry

from .bundle import Bundle
from .gait import Gait
from .motion import Motion

MAX_GRAVITY_Z_ERROR = 0.5


class PolicyRunner:
    """仅依赖观测与策略资产的纯推理状态机，可在 Sim 与实物之间共用。"""

    def __init__(
        self,
        bundle: Bundle,
        *,
        mode: str = "clip",
        motion: Motion | None = None,
        geometry: DogGeometry | None = None,
    ):
        if mode not in ("clip", "teleop"):
            raise ValueError("mode must be clip or teleop")
        self.bundle = bundle
        self.mode = mode
        self.tracker = None
        from .tracker import Tracker
        self.tracker = Tracker(bundle)
        self.geometry = geometry or DogGeometry.load()
        if mode == "teleop":
            self.gait = Gait(self.geometry, bundle.home)
            self.motion = self.gait.stand()
        else:
            if motion is None:
                raise ValueError("clip mode requires a Motion instance")
            self.gait = None
            self.motion = motion
        self.requested_yaw = 0.0
        self.heading_target: float | None = None
        self.frame = 0
        self.running = False

    def reset(self) -> None:
        self.tracker.reset()
        if self.gait is not None:
            self.gait.reset()
        self.requested_yaw = 0.0
        self.heading_target = None
        self.frame = 0
        self.running = True

    def stop(self) -> None:
        self.running = False

    def set_velocity(self, linear: float, yaw: float) -> None:
        if self.gait is None:
            return
        if abs(yaw) <= TELEOP_YAW_DEADBAND:
            yaw = 0.0
        self.gait.set_velocity(linear, yaw)
        self.requested_yaw = float(self.gait.command[1])
        if self.requested_yaw != 0.0 or self.gait.command[0] == 0.0:
            self.heading_target = None

    def initial_state_vector(self) -> list[float]:
        return self.motion.initial_state_vector()

    def reference_for_frame(self, frame: int) -> tuple[float, float]:
        if self.gait is not None:
            return self.gait.height, -1.0
        idx = min(max(frame, 0), len(self.motion) - 1)
        return float(self.motion.root_position[idx, 2]), float(self.motion.gravity_body[idx, 2])

    def step(
        self,
        observation: RobotObservation,
        orientation_wxyz: tuple[float, float, float, float] | None = None,
        *,
        check_gravity: bool = True,
    ) -> JointTargets | None:
        """根据当前观测生成下一周期的 12 个关节目标；片段播完时返回 None。"""
        if not self.running:
            raise RuntimeError("Policy runner is paused")
        if check_gravity and self.frame > 0:
            _, ref_grav_z = self.reference_for_frame(self.frame - 1)
            if abs(observation.projected_gravity[2] - ref_grav_z) > MAX_GRAVITY_Z_ERROR:
                self.stop()
                raise RuntimeError(f"Root orientation error exceeded the limit at frame {self.frame}")

        if self.gait is None:
            if self.frame >= len(self.motion):
                self.stop()
                return None
            goal = self.motion.goal(self.frame)
            targets = self.tracker.predict(observation, goal)
            self.frame += 1
            return targets

        if self.requested_yaw == 0.0 and self.gait.command[0] != 0.0 and orientation_wxyz is not None:
            # 每次开始直行或结束转向时锁定实际朝向，后续速度更新沿用该目标。
            w, x, y, z = orientation_wxyz
            heading = atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))
            if self.heading_target is None:
                self.heading_target = heading
            error = remainder(self.heading_target - heading, 2.0 * pi)
            self.gait.set_velocity(self.gait.command[0], TELEOP_HEADING_GAIN * error)

        goal = self.gait.goal()
        prediction = self.tracker.predict(observation, goal)
        reference = goal[0, :12] + self.gait.home
        # 合成步态与训练片段的分布不同，遥控模式约束策略对参考的修正量。
        correction = np.clip(0.2 * (np.asarray(prediction.position) - reference), -0.09, 0.09)
        targets = np.clip(reference + correction, self.geometry.limits[:, 0], self.geometry.limits[:, 1])
        self.frame += 1
        return JointTargets(prediction.names, tuple(map(float, targets)))
