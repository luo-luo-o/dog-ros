"""ROS 2 推理中心节点：接收 /cmd_vel、/joint_states 和 /imu，发布 /joint_commands。"""

import hashlib
import os
import re
from pathlib import Path
from threading import Event, Lock
from time import monotonic

import rclpy
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.callback_groups import MutuallyExclusiveCallbackGroup
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger

from dog_controller.config import (
    KEY_TIMEOUT,
    TOPIC_CMD_VEL,
    TOPIC_IMU,
    TOPIC_JOINT_COMMANDS,
    TOPIC_JOINT_STATES,
    TOPIC_SIM_INITIAL_STATE,
)
from dog_controller.kinematics import DogGeometry
from dog_controller.ros_messages import (
    joint_targets_to_message,
    observation_from_messages,
    stamp_ns,
)

from .bundle import PERIOD_NS, Bundle, valid_name
from .motion import Motion
from .runner import PolicyRunner

PREVIEW_HOLD_SECONDS = 0.6
RESET_SEQ_PATTERN = re.compile(r"seq=(\d+)\s+time_ns=(\d+)(?:\s+state_id=(\d+))?")


class PolicyNode(Node):
    def __init__(self):
        super().__init__("dog_policy")
        self._lock = Lock()
        self._server_group = MutuallyExclusiveCallbackGroup()
        self._client_group = MutuallyExclusiveCallbackGroup()
        self._io_group = MutuallyExclusiveCallbackGroup()

        for name, default in (
            ("policy_dir", os.environ.get("DOG_POLICY_DIR", "policies/deploy")),
            ("motion_dir", os.environ.get("DOG_MOTION_DIR", "motions/dog")),
            ("clip", ""),
            ("policy_version", ""),
            ("mode", "clip"),
            ("sync", "lockstep"),
            ("preview", False),
            ("auto_play", False),
            ("sim_reset_service", "/dog_sim/reset"),
            ("sim_stop_service", "/dog_sim/stop"),
            ("sim_initial_state_topic", TOPIC_SIM_INITIAL_STATE),
        ):
            self.declare_parameter(name, default, ParameterDescriptor(read_only=True))

        self.runner: PolicyRunner | None = None
        self.driving = False
        self.lockstep = True
        self.preview_enabled = False
        self.loop_playback = False
        self.preview_repeat_at = 0.0
        self.auto_play_pending = False
        self.command_time = float("-inf")

        self.resetting = False
        self.expected_frame_id: str | None = None
        self.last_processed_key: tuple[str, int] | None = None
        self.joints_by_key: dict[tuple[str, int], JointState] = {}
        self.imu_by_key: dict[tuple[str, int], Imu] = {}
        self.latest_joint: JointState | None = None
        self.latest_imu: Imu | None = None
        self.initial_state_id = 1

        self.command_publisher = self.create_publisher(JointState, TOPIC_JOINT_COMMANDS, 10)
        self.initial_state_publisher = None
        self.sim_reset_client = None
        self.sim_stop_client = None

    def configure(self) -> None:
        bundle = Bundle.load(
            Path(self.get_parameter("policy_dir").value),
            self.get_parameter("policy_version").value or None,
        )
        mode = self.get_parameter("mode").value
        if mode not in ("clip", "teleop"):
            raise ValueError("mode must be clip or teleop")
        sync = self.get_parameter("sync").value
        if sync not in ("lockstep", "free_run"):
            raise ValueError("sync must be lockstep or free_run")

        self.driving = mode == "teleop"
        self.lockstep = sync == "lockstep"
        self.preview_enabled = not self.driving and bool(self.get_parameter("preview").value)
        self.auto_play_pending = self.driving or self.preview_enabled or bool(self.get_parameter("auto_play").value)

        geometry = DogGeometry.load()
        if self.driving:
            self.runner = PolicyRunner(bundle, mode="teleop", geometry=geometry)
            clip_desc = "teleop"
        else:
            clip = valid_name(self.get_parameter("clip").value or bundle.clip)
            clip_path = Path(self.get_parameter("motion_dir").value) / f"{clip}.npz"
            if clip == bundle.clip and hashlib.sha256(clip_path.read_bytes()).hexdigest() != bundle.clip_sha256:
                raise ValueError("Default motion clip checksum mismatch")
            motion = Motion.load(clip_path, bundle.home)
            self.runner = PolicyRunner(bundle, mode="clip", motion=motion, geometry=geometry)
            clip_desc = f"{clip} ({len(motion)} frames)"

        init_topic = str(self.get_parameter("sim_initial_state_topic").value).strip()
        if init_topic:
            latched = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.initial_state_publisher = self.create_publisher(Float64MultiArray, init_topic, latched)
            self._publish_initial_state()

        reset_srv = str(self.get_parameter("sim_reset_service").value).strip()
        stop_srv = str(self.get_parameter("sim_stop_service").value).strip()
        if reset_srv:
            self.sim_reset_client = self.create_client(Trigger, reset_srv, callback_group=self._client_group)
        if stop_srv:
            self.sim_stop_client = self.create_client(Trigger, stop_srv, callback_group=self._client_group)

        self.create_subscription(JointState, TOPIC_JOINT_STATES, self._on_joint_states, 32, callback_group=self._io_group)
        self.create_subscription(Imu, TOPIC_IMU, self._on_imu, 32, callback_group=self._io_group)
        self.create_subscription(Twist, TOPIC_CMD_VEL, self._on_cmd_vel, 10, callback_group=self._io_group)

        self.create_service(Trigger, "~/play", self._play, callback_group=self._server_group)
        self.create_service(Trigger, "~/stop", self._stop, callback_group=self._server_group)
        self.create_timer(
            PERIOD_NS / 1e9,
            self._tick,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
            callback_group=self._io_group,
        )
        self.create_timer(
            0.05,
            self._lifecycle_tick,
            clock=Clock(clock_type=ClockType.STEADY_TIME),
            callback_group=self._server_group,
        )
        self.get_logger().info(f"Policy {bundle.name} is ready ({mode}, {sync}): {clip_desc}")

    def _publish_initial_state(self) -> None:
        if self.initial_state_publisher is None or self.runner is None:
            return
        msg = Float64MultiArray()
        msg.layout.data_offset = self.initial_state_id
        msg.data = self.runner.initial_state_vector()
        self.initial_state_publisher.publish(msg)

    def _call_trigger(self, client, timeout: float = 5.0) -> tuple[bool, str]:
        if client is None:
            return True, ""
        deadline = monotonic() + timeout
        while not client.service_is_ready():
            if monotonic() >= deadline or not rclpy.ok():
                return False, "Backend service is not ready"
            Event().wait(0.02)
        done = Event()
        future = client.call_async(Trigger.Request())
        future.add_done_callback(lambda _: done.set())
        remaining = max(0.1, deadline - monotonic())
        if not done.wait(remaining):
            return False, "Timed out waiting for backend service"
        response = future.result()
        return bool(response.success), str(response.message)

    def _start_playback(self, *, loop: bool = False) -> None:
        with self._lock:
            self.resetting = True
            self.runner.stop()
            self.loop_playback = False
            self.expected_frame_id = None
            self.last_processed_key = None
            self.joints_by_key.clear()
            self.imu_by_key.clear()
            self.latest_joint = None
            self.latest_imu = None

        if self.sim_reset_client is not None:
            if self.initial_state_publisher is not None:
                deadline = monotonic() + 2.0
                while self.initial_state_publisher.get_subscription_count() == 0 and monotonic() < deadline:
                    Event().wait(0.01)
                self._publish_initial_state()
            ok, message = self._call_trigger(self.sim_reset_client)
            if not ok:
                with self._lock:
                    self.resetting = False
                raise RuntimeError(f"Failed to reset simulation backend: {message}")
            match = RESET_SEQ_PATTERN.search(message)
            if match and match.group(3) is not None and int(match.group(3)) != self.initial_state_id:
                # 极少数 DDS 发现顺序下补发一次初态后再复位。
                self._publish_initial_state()
                Event().wait(0.05)
                ok, message = self._call_trigger(self.sim_reset_client)
                if not ok:
                    with self._lock:
                        self.resetting = False
                    raise RuntimeError(f"Failed to reset simulation backend: {message}")
                match = RESET_SEQ_PATTERN.search(message)
            frame_id = f"sim:{match.group(1)}" if match else None
        else:
            frame_id = None

        with self._lock:
            self.runner.reset()
            self.command_time = float("-inf")
            self.expected_frame_id = frame_id
            self.last_processed_key = None
            self.resetting = False
            self.loop_playback = loop and self.preview_enabled
            if self.lockstep:
                self._try_lockstep_locked()

    def _pause_playback(self, *, stop_sim: bool = True) -> None:
        with self._lock:
            self.loop_playback = False
            self.auto_play_pending = False
            self.resetting = False
            if self.runner is not None:
                self.runner.stop()
        if stop_sim and self.sim_stop_client is not None and self.sim_stop_client.service_is_ready():
            self.sim_stop_client.call_async(Trigger.Request())

    def _play(self, request, response):
        del request
        try:
            self.auto_play_pending = False
            self._start_playback(loop=False)
        except Exception as error:
            self._pause_playback(stop_sim=False)
            response.success = False
            response.message = f"Failed to start playback: {error}"
            self.get_logger().error(response.message)
        else:
            response.success = True
            response.message = "Playback started from the first frame"
        return response

    def _stop(self, request, response):
        del request
        self._pause_playback(stop_sim=True)
        response.success = True
        response.message = "Playback paused"
        return response

    def _lifecycle_tick(self) -> None:
        if self.auto_play_pending:
            if self.sim_reset_client is None or self.sim_reset_client.service_is_ready():
                self.auto_play_pending = False
                try:
                    self._start_playback(loop=self.preview_enabled)
                except Exception as error:
                    self.get_logger().error(f"Auto-play failed: {error}")
            return
        repeat = False
        with self._lock:
            if (
                self.loop_playback
                and not self.resetting
                and self.runner is not None
                and not self.runner.running
                and monotonic() >= self.preview_repeat_at
            ):
                repeat = True
        if repeat:
            try:
                self._start_playback(loop=True)
            except Exception as error:
                self._pause_playback(stop_sim=False)
                self.get_logger().error(f"Preview replay failed: {error}")

    def _on_cmd_vel(self, msg: Twist) -> None:
        with self._lock:
            if self.driving and self.runner is not None and self.runner.running:
                self.runner.set_velocity(msg.linear.x, msg.angular.z)
                self.command_time = monotonic()

    def _on_joint_states(self, msg: JointState) -> None:
        key = (msg.header.frame_id, stamp_ns(msg.header.stamp))
        with self._lock:
            self.latest_joint = msg
            if self.lockstep:
                self.joints_by_key[key] = msg
                if len(self.joints_by_key) > 32:
                    oldest = next(iter(self.joints_by_key))
                    del self.joints_by_key[oldest]
                self._try_lockstep_locked()

    def _on_imu(self, msg: Imu) -> None:
        key = (msg.header.frame_id, stamp_ns(msg.header.stamp))
        with self._lock:
            self.latest_imu = msg
            if self.lockstep:
                self.imu_by_key[key] = msg
                if len(self.imu_by_key) > 32:
                    oldest = next(iter(self.imu_by_key))
                    del self.imu_by_key[oldest]
                self._try_lockstep_locked()

    def _apply_teleop_timeout_locked(self) -> None:
        if self.driving and self.runner is not None and self.runner.running:
            if monotonic() - self.command_time > KEY_TIMEOUT:
                self.runner.set_velocity(0.0, 0.0)

    def _infer_and_publish_locked(self, joint_msg: JointState, imu_msg: Imu, key: tuple[str, int]) -> None:
        self._apply_teleop_timeout_locked()
        try:
            obs, quat = observation_from_messages(joint_msg, imu_msg)
            targets = self.runner.step(obs, quat)
        except Exception as error:
            self.runner.stop()
            self.loop_playback = False
            self.get_logger().error(f"Playback interrupted: {error}")
            if self.sim_stop_client is not None and self.sim_stop_client.service_is_ready():
                self.sim_stop_client.call_async(Trigger.Request())
            return
        self.last_processed_key = key
        if targets is None:
            if self.loop_playback:
                self.preview_repeat_at = monotonic() + PREVIEW_HOLD_SECONDS
            else:
                self.get_logger().info(f"Playback complete ({self.runner.frame} frames)")
                if self.sim_stop_client is not None and rclpy.ok() and self.sim_stop_client.service_is_ready():
                    self.sim_stop_client.call_async(Trigger.Request())
            return
        if not rclpy.ok():
            return
        frame_id, obs_time_ns = key
        cmd_msg = joint_targets_to_message(targets, obs_time_ns, frame_id=frame_id)
        self.command_publisher.publish(cmd_msg)

    def _try_lockstep_locked(self) -> None:
        if self.resetting or self.runner is None or not self.runner.running:
            return
        matched = [
            key for key in self.joints_by_key
            if key in self.imu_by_key
            and (self.expected_frame_id is None or key[0] == self.expected_frame_id)
            and key != self.last_processed_key
        ]
        if not matched:
            return
        matched.sort(key=lambda item: item[1])
        key = matched[-1]
        joint_msg = self.joints_by_key.pop(key)
        imu_msg = self.imu_by_key.pop(key)
        self._infer_and_publish_locked(joint_msg, imu_msg, key)

    def _tick(self) -> None:
        with self._lock:
            if self.resetting or self.runner is None or not self.runner.running:
                return
            self._apply_teleop_timeout_locked()
            if self.lockstep:
                return
            if self.latest_joint is None or self.latest_imu is None:
                return
            frame_id = self.latest_joint.header.frame_id
            if self.expected_frame_id is not None and frame_id != self.expected_frame_id:
                return
            obs_time_ns = stamp_ns(self.latest_joint.header.stamp)
            self._infer_and_publish_locked(self.latest_joint, self.latest_imu, (frame_id, obs_time_ns))


def main():
    rclpy.init()
    node = PolicyNode()
    executor = MultiThreadedExecutor(num_threads=4)
    status = 0
    try:
        node.configure()
        executor.add_node(node)
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as error:
        if rclpy.ok():
            node.get_logger().fatal(f"Policy node failed: {error}")
            status = 1
    finally:
        executor.shutdown()
        executor.remove_node(node)
        node.destroy_node()
        rclpy.try_shutdown()
    return status
