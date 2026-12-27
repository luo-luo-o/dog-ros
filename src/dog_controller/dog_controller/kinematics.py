"""基于 URDF 的四足几何与纯 NumPy 正逆运动学，不依赖 MuJoCo。"""

from dataclasses import dataclass
from pathlib import Path
import xml.etree.ElementTree as ET

import numpy as np

from .config import JOINT_NAMES, LEGS


@dataclass(frozen=True)
class DogGeometry:
    hips: np.ndarray
    thighs: np.ndarray
    thigh_length: np.ndarray
    calf_length: np.ndarray
    foot_offsets: np.ndarray
    lateral: np.ndarray
    foot_radius: float
    limits: np.ndarray

    @classmethod
    def from_urdf(cls, path: Path) -> "DogGeometry":
        root = ET.parse(path).getroot()
        joints = {
            joint.attrib["name"]: joint
            for joint in root.findall("joint")
            if joint.attrib.get("type") == "revolute"
        }
        if len(joints) != len(JOINT_NAMES) or set(joints) != set(JOINT_NAMES):
            raise ValueError("URDF joints do not match controller JOINT_NAMES")
        links = {link.attrib["name"]: link for link in root.findall("link")}

        hips, thighs, thigh_lengths, foot_offsets, radii, limits = [], [], [], [], [], []
        for leg in LEGS:
            hip_xyz = list(map(float, joints[f"{leg}_hip_joint"].find("origin").attrib["xyz"].split()))
            thigh_xyz = list(map(float, joints[f"{leg}_thigh_joint"].find("origin").attrib["xyz"].split()))
            calf_xyz = list(map(float, joints[f"{leg}_calf_joint"].find("origin").attrib["xyz"].split()))
            calf_link = links[f"{leg}_calf"]
            foot = next(
                (col for col in calf_link.findall("collision")
                 if col.attrib.get("name") == f"{leg}_foot_collision"),
                None,
            )
            if foot is None:
                raise ValueError(f"Missing {leg}_foot_collision in URDF")
            foot_xyz = list(map(float, foot.find("origin").attrib["xyz"].split()))
            radius = float(foot.find("geometry/sphere").attrib["radius"])
            hips.append(hip_xyz)
            thighs.append(thigh_xyz)
            thigh_lengths.append(-calf_xyz[2])
            foot_offsets.append(foot_xyz)
            radii.append(radius)
            for part in ("hip", "thigh", "calf"):
                lim = joints[f"{leg}_{part}_joint"].find("limit").attrib
                limits.append((float(lim["lower"]), float(lim["upper"])))

        hips_arr = np.asarray(hips, dtype=np.float64)
        thighs_arr = np.asarray(thighs, dtype=np.float64)
        foot_arr = np.asarray(foot_offsets, dtype=np.float64)
        return cls(
            hips=hips_arr,
            thighs=thighs_arr,
            thigh_length=np.asarray(thigh_lengths, dtype=np.float64),
            calf_length=-foot_arr[:, 2],
            foot_offsets=foot_arr,
            lateral=thighs_arr[:, 1] + foot_arr[:, 1],
            foot_radius=float(radii[0]),
            limits=np.asarray(limits, dtype=np.float64),
        )

    @classmethod
    def default(cls) -> "DogGeometry":
        """与 dog.urdf 一致的内置几何，用于不挂载 URDF 的实物容器。"""
        hips = np.array([
            [0.175033, 0.095, -0.002658],
            [0.175033, -0.095, -0.002658],
            [-0.174967, 0.095, -0.002658],
            [-0.174967, -0.095, -0.002658],
        ], dtype=np.float64)
        thighs = np.array([
            [-0.01671, 0.01671, -0.02309],
            [-0.01671, -0.01671, -0.02309],
            [0.01671, 0.01671, -0.02309],
            [0.01671, -0.01671, -0.02309],
        ], dtype=np.float64)
        foot_offsets = np.array([
            [0.0, -0.027151, -0.1392911],
            [0.0, 0.027151, -0.1392911],
            [0.0, -0.027151, -0.1392911],
            [0.0, 0.027151, -0.1392911],
        ], dtype=np.float64)
        limits = np.tile(np.array([[-0.8, 0.8], [-1.5, 2.5], [-2.6, -0.05]], dtype=np.float64), (4, 1))
        return cls(
            hips=hips,
            thighs=thighs,
            thigh_length=np.full(4, 0.12, dtype=np.float64),
            calf_length=-foot_offsets[:, 2],
            foot_offsets=foot_offsets,
            lateral=thighs[:, 1] + foot_offsets[:, 1],
            foot_radius=0.0135,
            limits=limits,
        )

    @classmethod
    def load(cls, urdf_path: Path | None = None) -> "DogGeometry":
        if urdf_path is not None:
            return cls.from_urdf(urdf_path)
        try:
            from ament_index_python.packages import get_package_share_directory
            installed = Path(get_package_share_directory("dog_controller")) / "model/dog/dog.urdf"
            if installed.is_file():
                return cls.from_urdf(installed)
        except Exception:
            pass
        local = Path(__file__).resolve().parents[1] / "model/dog/dog.urdf"
        if local.is_file():
            return cls.from_urdf(local)
        return cls.default()

    def forward_kinematics(self, joint_positions: np.ndarray) -> np.ndarray:
        """计算四足在 trunk 坐标系下的三维位置，形状 (4, 3)。"""
        q = np.asarray(joint_positions, dtype=np.float64).reshape(4, 3)
        q0, q1, q2 = q[:, 0], q[:, 1], q[:, 2]
        c0, s0 = np.cos(q0), np.sin(q0)
        c1, s1 = np.cos(q1), np.sin(q1)
        c2, s2 = np.cos(q2), np.sin(q2)

        fx, fy, fz = self.foot_offsets[:, 0], self.foot_offsets[:, 1], self.foot_offsets[:, 2]
        tx = fx * c2 + fz * s2
        ty = fy
        tz = -fx * s2 + fz * c2 - self.thigh_length

        hx = tx * c1 + tz * s1 + self.thighs[:, 0]
        hy = ty + self.thighs[:, 1]
        hz = -tx * s1 + tz * c1 + self.thighs[:, 2]

        bx = hx + self.hips[:, 0]
        by = hy * c0 - hz * s0 + self.hips[:, 1]
        bz = hy * s0 + hz * c0 + self.hips[:, 2]
        return np.stack((bx, by, bz), axis=-1)

    def inverse_kinematics(self, feet: np.ndarray) -> np.ndarray:
        """求取朝下的髋关节分支及负角度的膝关节分支，返回 (..., 12) 关节角。"""
        offset = feet - self.hips
        x = offset[..., 0] - self.thighs[:, 0]
        y, z = offset[..., 1], offset[..., 2]
        down = -np.sqrt(np.maximum(y * y + z * z - self.lateral**2, 1e-12))
        hip = np.arctan2(z, y) - np.arctan2(down, self.lateral)
        z_plane = down - self.thighs[:, 2]
        l1, l2 = self.thigh_length, self.calf_length
        cosine = (x * x + z_plane * z_plane - l1 * l1 - l2 * l2) / (2 * l1 * l2)
        calf = -np.arccos(np.clip(cosine, -1.0, 1.0))
        thigh = np.arctan2(-x, -z_plane) - np.arctan2(l2 * np.sin(calf), l1 + l2 * np.cos(calf))
        angles = np.stack((hip, thigh, calf), axis=-1)
        angles = (angles + np.pi) % (2 * np.pi) - np.pi
        return np.clip(angles.reshape((*angles.shape[:-2], 12)), self.limits[:, 0], self.limits[:, 1])
