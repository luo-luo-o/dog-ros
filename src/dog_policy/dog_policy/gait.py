"""将机体速度命令转换为 dog-v2 的前视动作参考，基于 URDF 几何与纯 NumPy 运动学。"""

import numpy as np

from dog_controller.config import LEGS, MAX_SPEED, MAX_YAW
from dog_controller.kinematics import DogGeometry

from .bundle import GOAL_FRAMES, PERIOD_NS
from .motion import Motion

DT = PERIOD_NS / 1e9
FREQUENCY = 1.65
STANCE_RATIO = 0.65
STEP_HEIGHT = 0.035


def _resolve_geometry(source) -> DogGeometry:
    if isinstance(source, DogGeometry):
        return source
    if hasattr(source, "model") and hasattr(source, "limits"):
        # 兼容直接传入 MujocoBackend 的旧调用方。
        model = source.model
        hips = np.array([model.body(f"{leg}_hip").pos for leg in LEGS], dtype=np.float64)
        thighs = np.array([model.body(f"{leg}_thigh").pos for leg in LEGS], dtype=np.float64)
        thigh_length = np.array([-model.body(f"{leg}_calf").pos[2] for leg in LEGS], dtype=np.float64)
        foot_offsets = np.array([model.site(leg).pos for leg in LEGS], dtype=np.float64)
        return DogGeometry(
            hips=hips,
            thighs=thighs,
            thigh_length=thigh_length,
            calf_length=-foot_offsets[:, 2],
            foot_offsets=foot_offsets,
            lateral=thighs[:, 1] + foot_offsets[:, 1],
            foot_radius=float(model.geom("FL_foot_collision").size[0]),
            limits=np.asarray(source.limits, dtype=np.float64),
        )
    raise TypeError("Gait expects a DogGeometry or compatible backend")


class Gait:
    def __init__(self, geometry: DogGeometry, home: np.ndarray):
        self.geometry = _resolve_geometry(geometry)
        self.home = np.asarray(home, dtype=np.float32)
        self.hips = self.geometry.hips
        self.thighs = self.geometry.thighs
        self.thigh_length = self.geometry.thigh_length
        self.calf_length = self.geometry.calf_length
        self.lateral = self.geometry.lateral
        self.limits = self.geometry.limits

        self.feet = self.geometry.forward_kinematics(self.home)
        self.feet[:, 2] = np.median(self.feet[:, 2])
        self.height = float(-self.feet[0, 2] + self.geometry.foot_radius)
        self.command = np.zeros(2)
        self.velocity = np.zeros(2)
        self.phase = 0.0
        self.previous = self._angles(self.feet).copy()

    def stand(self) -> Motion:
        angles = self._angles(self.feet)[None, :]
        zeros = np.zeros((1, 3))
        # 下压 1e-9 m 消除浮点舍入导致的单足初始接触不对称，使四足在 t=0 对称着地。
        return Motion(
            angles, np.zeros_like(angles), np.array([[0.0, 0.0, self.height - 1e-9]]),
            np.array([[1.0, 0.0, 0.0, 0.0]]), zeros, zeros, np.array([[0.0, 0.0, -1.0]]),
            np.zeros((1, 34)),
        )

    def set_velocity(self, linear: float, yaw: float) -> None:
        if not np.isfinite([linear, yaw]).all():
            self.command.fill(0)
        else:
            self.command[:] = np.clip([linear, yaw], [-MAX_SPEED, -MAX_YAW], [MAX_SPEED, MAX_YAW])

    def reset(self) -> None:
        self.command.fill(0)
        self.velocity.fill(0)
        self.phase = 0.0
        self.previous = self._angles(self.feet)

    def goal(self) -> np.ndarray:
        # 前视各帧按当前限加速度推演。只推进首帧的规划状态。
        steps = np.arange(1, GOAL_FRAMES + 1)
        acceleration = np.array([0.55, 1.8])
        delta = self.command - self.velocity
        velocity = self.velocity + np.sign(delta) * np.minimum(
            np.abs(delta), steps[:, None] * DT * acceleration,
        )
        phases = self.phase + steps * DT * FREQUENCY
        legs = (phases[:, None] + np.array([0, 0.5, 0.5, 0])) % 1
        swing = np.clip((legs - STANCE_RATIO) / (1 - STANCE_RATIO), 0, 1)
        stride_position = np.where(
            legs < STANCE_RATIO, 0.5 - legs / STANCE_RATIO, -0.5 + swing**2 * (3 - 2 * swing),
        )
        linear, yaw = velocity.T
        foot_x = linear[:, None] - yaw[:, None] * self.feet[:, 1]
        foot_y = yaw[:, None] * self.feet[:, 0]
        stride_scale = stride_position * STANCE_RATIO / FREQUENCY
        lift_scale = np.clip(np.maximum(np.abs(linear) / 0.09, np.abs(yaw) / 0.30), 0, 1)
        targets = np.broadcast_to(self.feet, (GOAL_FRAMES, *self.feet.shape)).copy()
        targets[..., 0] += stride_scale * foot_x
        targets[..., 1] += stride_scale * foot_y
        targets[..., 2] += STEP_HEIGHT * np.sin(np.pi * swing) ** 2 * lift_scale[:, None]
        angles = self._angles(targets)
        angle_velocity = np.diff(angles, axis=0, prepend=self.previous[None, :]) / DT

        features = np.zeros((GOAL_FRAMES, 34), np.float32)
        features[:, :12] = angles - self.home
        features[:, 12:24] = angle_velocity
        features[:, 26] = -1
        features[:, 29] = yaw
        features[:, 30] = linear
        features[:, 33] = self.height
        self.velocity[:] = velocity[0]
        self.phase = phases[0] % 1
        self.previous = angles[0].copy()
        return features.reshape(1, -1)

    def _angles(self, feet: np.ndarray) -> np.ndarray:
        return self.geometry.inverse_kinematics(feet)
