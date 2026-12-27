"""ROS 2 标准消息与控制层结构体之间的无状态转换。"""

from math import atan2, isfinite, sqrt

from builtin_interfaces.msg import Time
from sensor_msgs.msg import Imu, JointState

from .config import BODY_FRAME, JOINT_NAMES
from .controller import normalize_joint_targets
from .interfaces import JointTargets, RobotObservation


def stamp_ns(stamp: Time) -> int:
    return int(stamp.sec) * 1_000_000_000 + int(stamp.nanosec)


def ns_to_stamp(time_ns: int) -> Time:
    sec, nanosec = divmod(int(time_ns), 1_000_000_000)
    return Time(sec=sec, nanosec=nanosec)


def quaternion_to_gravity(w: float, x: float, y: float, z: float) -> tuple[float, float, float]:
    norm = sqrt(w * w + x * x + y * y + z * z)
    if not isfinite(norm) or norm < 1e-3:
        raise ValueError("Invalid IMU orientation quaternion")
    w, x, y, z = w / norm, x / norm, y / norm, z / norm
    return (2.0 * (w * y - x * z), -2.0 * (y * z + w * x), 2.0 * (x * x + y * y) - 1.0)


def quaternion_to_yaw(w: float, x: float, y: float, z: float) -> float:
    return atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def observation_from_messages(
    joints: JointState,
    imu: Imu,
) -> tuple[RobotObservation, tuple[float, float, float, float]]:
    """按规范关节顺序组装 RobotObservation，并返回归一化前的 (w, x, y, z) 姿态四元数。"""
    if len(joints.name) != len(JOINT_NAMES) or set(joints.name) != set(JOINT_NAMES):
        raise ValueError("JointState names do not match canonical JOINT_NAMES")
    if len(joints.position) != len(JOINT_NAMES) or len(joints.velocity) != len(JOINT_NAMES):
        raise ValueError("JointState position or velocity length mismatch")
    by_name = {
        name: (float(pos), float(vel))
        for name, pos, vel in zip(joints.name, joints.position, joints.velocity)
    }
    position = tuple(by_name[name][0] for name in JOINT_NAMES)
    velocity = tuple(by_name[name][1] for name in JOINT_NAMES)
    quat = (
        float(imu.orientation.w),
        float(imu.orientation.x),
        float(imu.orientation.y),
        float(imu.orientation.z),
    )
    angular = (
        float(imu.angular_velocity.x),
        float(imu.angular_velocity.y),
        float(imu.angular_velocity.z),
    )
    if not all(map(isfinite, (*position, *velocity, *quat, *angular))):
        raise ValueError("Observation message contains non-finite values")
    gravity = quaternion_to_gravity(*quat)
    return RobotObservation(position, velocity, angular, gravity), quat


def joint_targets_to_message(
    targets: JointTargets,
    time_ns: int,
    frame_id: str = "",
) -> JointState:
    normalized = normalize_joint_targets(targets)
    msg = JointState()
    msg.header.stamp = ns_to_stamp(time_ns)
    msg.header.frame_id = frame_id
    msg.name = list(normalized.names)
    msg.position = list(map(float, normalized.position))
    return msg


def joint_targets_from_message(msg: JointState) -> JointTargets:
    return normalize_joint_targets(JointTargets(tuple(msg.name), tuple(map(float, msg.position))))


def observation_to_messages(
    observation: RobotObservation,
    quaternion_wxyz: tuple[float, float, float, float],
    time_ns: int,
    frame_id: str = BODY_FRAME,
) -> tuple[JointState, Imu]:
    stamp = ns_to_stamp(time_ns)
    joints = JointState()
    joints.header.stamp = stamp
    joints.header.frame_id = frame_id
    joints.name = list(JOINT_NAMES)
    joints.position = list(map(float, observation.position))
    joints.velocity = list(map(float, observation.velocity))

    imu = Imu()
    imu.header.stamp = stamp
    imu.header.frame_id = frame_id
    imu.orientation.w = float(quaternion_wxyz[0])
    imu.orientation.x = float(quaternion_wxyz[1])
    imu.orientation.y = float(quaternion_wxyz[2])
    imu.orientation.z = float(quaternion_wxyz[3])
    imu.angular_velocity.x = float(observation.angular_velocity[0])
    imu.angular_velocity.y = float(observation.angular_velocity[1])
    imu.angular_velocity.z = float(observation.angular_velocity[2])
    return joints, imu
