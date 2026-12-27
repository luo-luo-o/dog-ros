"""安装后的 MJCF 与 URDF 绑定，以及同步物理后端。"""

import math
import xml.etree.ElementTree as ET
from pathlib import Path

from typing import Sequence

import mujoco
import numpy as np

from dog_controller.config import BODY_FRAME, JOINT_NAMES
from dog_controller.interfaces import FootTargets, JointTargets, RobotObservation
from dog_policy.motion import Motion

from .config import PHYSICS_STEP_NS
from .htd45h import response_from_env


class MujocoBackend:
    def __init__(self, model_path: Path, urdf_path: Path):
        meshes = {f"meshes/{path.name}": path.read_bytes()
                  for path in (urdf_path.parent / "meshes").glob("*.stl")}
        self.model = mujoco.MjModel.from_xml_string(model_path.read_text(encoding="utf-8"), meshes)
        self.data = mujoco.MjData(self.model)
        self.response = response_from_env(np, self.model.opt.timestep)
        self.root = self.model.body(BODY_FRAME).id
        roots = np.flatnonzero(self.model.jnt_type == mujoco.mjtJoint.mjJNT_FREE)
        if len(roots) != 1 or self.model.jnt_bodyid[roots[0]] != self.root:
            raise ValueError("The MJCF must have a single free joint on the trunk")
        self.root_qpos = int(self.model.jnt_qposadr[roots[0]])
        self.root_qvel = int(self.model.jnt_dofadr[roots[0]])

        model = self.model
        joints = [model.joint(name).id for name in JOINT_NAMES]
        if model.njnt != len(joints) + 1 or model.nu != len(joints):
            raise ValueError("Unexpected joint or actuator count in the MJCF")
        if not np.all(model.jnt_type[joints] == mujoco.mjtJoint.mjJNT_HINGE):
            raise ValueError("Dog leg joints must be hinge joints")
        self.qpos = model.jnt_qposadr[joints]
        self.qvel = model.jnt_dofadr[joints]
        self.actuators = [model.actuator(name).id for name in JOINT_NAMES]
        if not np.all(model.actuator_trntype[self.actuators] == mujoco.mjtTrn.mjTRN_JOINT) or not np.array_equal(
            model.actuator_trnid[self.actuators, 0], joints
        ):
            raise ValueError("Incorrect MJCF actuator-to-joint mapping")
        self.limits = model.jnt_range[joints]
        self._check_urdf(urdf_path, joints)
        if not math.isclose(model.opt.timestep, PHYSICS_STEP_NS / 1e9, abs_tol=1e-12):
            raise ValueError("The MJCF timestep differs from the configured timestep")

    def _check_urdf(self, path, joints):
        revolute = [joint for joint in ET.parse(path).getroot().findall("joint")
                    if joint.attrib["type"] == "revolute"]
        by_name = {joint.attrib["name"]: joint for joint in revolute}
        if len(revolute) != len(JOINT_NAMES) or set(by_name) != set(JOINT_NAMES):
            raise ValueError("The URDF joint names differ from the controller joint names")
        for name, index, expected_range in zip(JOINT_NAMES, joints, self.limits):
            joint = by_name[name]
            axis = list(map(float, joint.find("axis").attrib["xyz"].split()))
            limits = joint.find("limit").attrib
            if not np.allclose(axis, self.model.jnt_axis[index]) or not np.allclose(
                [float(limits["lower"]), float(limits["upper"])], expected_range
            ) or not self.model.jnt_limited[index]:
                raise ValueError(f"The URDF and MJCF axes or limits differ for {name}")

    def reset_state(
        self,
        qpos: Sequence[float],
        qvel: Sequence[float],
        root_position: Sequence[float],
        root_quaternion: Sequence[float],
        root_velocity_world: Sequence[float],
        root_angular_body: Sequence[float],
    ) -> None:
        if self.response is not None:
            self.response.reset()
        mujoco.mj_resetData(self.model, self.data)
        self.data.qpos[self.qpos] = np.clip(qpos, self.limits[:, 0], self.limits[:, 1])
        self.data.qvel[self.qvel] = qvel
        self.data.qpos[self.root_qpos:self.root_qpos + 3] = root_position
        self.data.qpos[self.root_qpos + 3:self.root_qpos + 7] = root_quaternion
        self.data.qvel[self.root_qvel:self.root_qvel + 3] = root_velocity_world
        self.data.qvel[self.root_qvel + 3:self.root_qvel + 6] = root_angular_body
        self.data.ctrl[self.actuators] = self.data.qpos[self.qpos]
        self.target = self.data.qpos[self.qpos].copy()
        mujoco.mj_forward(self.model, self.data)

    def reset_state_vector(self, state: Sequence[float]) -> None:
        values = np.asarray(state, dtype=np.float64)
        if values.shape != (37,) or not np.all(np.isfinite(values)):
            raise ValueError("Initial state vector must contain 37 finite floats")
        self.reset_state(
            values[0:12], values[12:24], values[24:27],
            values[27:31], values[31:34], values[34:37],
        )

    def reset(self, motion: Motion) -> None:
        self.reset_state(
            motion.position[0],
            motion.velocity[0],
            motion.root_position[0],
            motion.root_quaternion[0],
            motion.root_velocity_world[0],
            motion.root_angular_body[0],
        )

    def advance(self, steps: int) -> None:
        start = self.data.time
        if self.response is None:
            mujoco.mj_step(self.model, self.data, nstep=steps)
        else:
            for _ in range(steps):
                self.data.ctrl[self.actuators] = self.response.step(
                    self.target, self.data.qpos[self.qpos])
                mujoco.mj_step(self.model, self.data)
        if not math.isclose(self.data.time, start + steps * self.model.opt.timestep, abs_tol=1e-9):
            raise RuntimeError("Unexpected MuJoCo time after stepping")
        if not np.all(np.isfinite(self.data.qpos)) or not np.all(np.isfinite(self.data.qvel)):
            raise RuntimeError("MuJoCo state contains non-finite values")

    @property
    def root_position(self) -> np.ndarray:
        return self.data.qpos[self.root_qpos:self.root_qpos + 3]

    @property
    def root_quaternion(self) -> np.ndarray:
        return self.data.qpos[self.root_qpos + 3:self.root_qpos + 7]

    def read(self) -> RobotObservation:
        # 自由关节的后三个速度分量已经位于机体坐标系。
        w, x, y, z = self.root_quaternion
        gravity = (2 * (w * y - x * z), -2 * (y * z + w * x), 2 * (x * x + y * y) - 1)
        return RobotObservation(
            tuple(self.data.qpos[self.qpos]),
            tuple(self.data.qvel[self.qvel]),
            tuple(self.data.qvel[self.root_qvel + 3:self.root_qvel + 6]),
            gravity,
        )

    def write_joints(self, targets: JointTargets) -> None:
        if self.response is None:
            self.data.ctrl[self.actuators] = targets.position
        else:
            self.target = np.asarray(targets.position)

    def write_feet(self, targets: FootTargets) -> None:
        raise NotImplementedError("The MuJoCo backend accepts joint position targets only")
