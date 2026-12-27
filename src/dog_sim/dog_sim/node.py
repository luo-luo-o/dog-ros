"""ROS 2 纯仿真执行端节点：接收 /joint_commands，推进 MuJoCo，发布 /joint_states、/imu 和 /clock。"""

import os
from pathlib import Path
from threading import Lock
from time import monotonic

import numpy as np
import rclpy
from ament_index_python.packages import get_package_share_directory
from geometry_msgs.msg import Twist
from rcl_interfaces.msg import ParameterDescriptor
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock as ClockMessage
from sensor_msgs.msg import Imu, JointState
from std_msgs.msg import Float64MultiArray
from std_srvs.srv import Trigger

from dog_controller.config import (
    TOPIC_CLOCK,
    TOPIC_CMD_VEL,
    TOPIC_IMU,
    TOPIC_JOINT_COMMANDS,
    TOPIC_JOINT_STATES,
    TOPIC_SIM_INITIAL_STATE,
)
from dog_controller.controller import Controller
from dog_controller.interfaces import JointTargets
from dog_controller.keyboard import TeleopKeyState
from dog_controller.kinematics import DogGeometry
from dog_controller.ros_messages import (
    joint_targets_from_message,
    ns_to_stamp,
    observation_to_messages,
    stamp_ns,
)
from dog_policy.bundle import PERIOD_NS

from .backend import MujocoBackend
from .config import MAX_GRAVITY_Z_ERROR, PHYSICS_STEP_NS, SUBSTEPS

DEFAULT_STAND_HOME = np.array([
    0.0, 0.5292036732051035, -1.481744357468247,
    0.0, 0.5292036732051035, -1.481744357468247,
    0.0, 0.8292036732051032, -1.5817443574682473,
    0.0, 0.8707963267948965, -1.62333701105804,
], dtype=np.float64)
MIN_ROOT_HEIGHT = 0.08


class SimulationNode(Node):
    def __init__(self):
        super().__init__("dog_sim")
        self._lock = Lock()
        self.backend: MujocoBackend | None = None
        self.controller: Controller | None = None
        self.viewer = None

        self.lockstep = True
        self.realtime = True
        self.driving = False
        self.check_termination = True

        self.active = False
        self.time_ns = 0
        self.reset_seq = 0
        self.initial_state: list[float] | None = None
        self.initial_state_id = 0
        self.pending_command: JointTargets | None = None
        self.latest_command: JointTargets | None = None
        self.teleop_keys = TeleopKeyState()

        for name, default in (
            ("sync", "lockstep"),
            ("realtime", True),
            ("viewer", os.environ.get("DOG_SIM_VIEWER", "false") == "true"),
            ("mode", "clip"),
            ("check_termination", True),
            ("initial_state_topic", TOPIC_SIM_INITIAL_STATE),
            ("policy_play_service", "/dog_policy/play"),
            ("policy_stop_service", "/dog_policy/stop"),
        ):
            self.declare_parameter(name, default, ParameterDescriptor(read_only=True))

        self.clock_publisher = self.create_publisher(ClockMessage, TOPIC_CLOCK, 32)
        self.joint_publisher = self.create_publisher(JointState, TOPIC_JOINT_STATES, 32)
        self.imu_publisher = self.create_publisher(Imu, TOPIC_IMU, 32)
        self.cmd_vel_publisher = self.create_publisher(Twist, TOPIC_CMD_VEL, 10)
        self.policy_play_client = None
        self.policy_stop_client = None

    def configure(self) -> None:
        if SUBSTEPS * PHYSICS_STEP_NS != PERIOD_NS:
            raise ValueError("Physics timestep and policy period do not match")
        sync = self.get_parameter("sync").value
        if sync not in ("lockstep", "free_run"):
            raise ValueError("sync must be lockstep or free_run")
        mode = self.get_parameter("mode").value
        if mode not in ("clip", "teleop"):
            raise ValueError("mode must be clip or teleop")

        self.lockstep = sync == "lockstep"
        self.realtime = bool(self.get_parameter("realtime").value)
        self.driving = mode == "teleop"
        self.check_termination = bool(self.get_parameter("check_termination").value)

        sim_share = Path(get_package_share_directory("dog_sim"))
        controller_share = Path(get_package_share_directory("dog_controller"))
        urdf_path = controller_share / "model/dog/dog.urdf"
        self.backend = MujocoBackend(sim_share / "model/dog.xml", urdf_path)
        self.controller = Controller(self.backend)
        self._default_initial_state = self._make_default_stand_state(urdf_path)
        self.backend.reset_state_vector(self._default_initial_state)

        if self.get_parameter("viewer").value:
            from .visualization import SimulationViewer

            self.viewer = SimulationViewer(self.backend)
            if self.driving:
                self.get_logger().info(
                    "MuJoCo viewer opened. Focus the viewer or run `ros2 run dog_controller teleop` "
                    "to send /cmd_vel to dog_policy."
                )
            else:
                self.get_logger().info("MuJoCo viewer opened. Press Space to play or pause via dog_policy.")

        init_topic = str(self.get_parameter("initial_state_topic").value).strip()
        if init_topic:
            latched = QoSProfile(
                depth=1,
                reliability=ReliabilityPolicy.RELIABLE,
                durability=DurabilityPolicy.TRANSIENT_LOCAL,
            )
            self.create_subscription(Float64MultiArray, init_topic, self._on_initial_state, latched)

        self.create_subscription(JointState, TOPIC_JOINT_COMMANDS, self._on_joint_commands, 32)
        self.create_service(Trigger, "~/reset", self._reset)
        self.create_service(Trigger, "~/stop", self._stop)
        self.create_service(Trigger, "~/resume", self._resume)

        play_srv = str(self.get_parameter("policy_play_service").value).strip()
        stop_srv = str(self.get_parameter("policy_stop_service").value).strip()
        if play_srv:
            self.policy_play_client = self.create_client(Trigger, play_srv)
        if stop_srv:
            self.policy_stop_client = self.create_client(Trigger, stop_srv)

        self.create_timer(PERIOD_NS / 1e9, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(f"Simulation backend ready ({sync}, realtime={self.realtime})")

    def _make_default_stand_state(self, urdf_path: Path) -> list[float]:
        geom = DogGeometry.from_urdf(urdf_path)
        feet = geom.forward_kinematics(DEFAULT_STAND_HOME)
        feet[:, 2] = np.median(feet[:, 2])
        height = float(-feet[0, 2] + geom.foot_radius)
        angles = geom.inverse_kinematics(feet)
        return [
            *map(float, angles),
            *([0.0] * 12),
            0.0, 0.0, height - 1e-9,
            1.0, 0.0, 0.0, 0.0,
            0.0, 0.0, 0.0,
            0.0, 0.0, 0.0,
        ]

    @property
    def _current_frame_id(self) -> str:
        return f"sim:{self.reset_seq}"

    def _on_initial_state(self, msg: Float64MultiArray) -> None:
        if len(msg.data) != 37:
            self.get_logger().error(f"Ignored invalid initial state length {len(msg.data)} (expected 37)")
            return
        with self._lock:
            self.initial_state = [float(x) for x in msg.data]
            self.initial_state_id = int(msg.layout.data_offset)

    def _reset(self, request, response):
        del request
        with self._lock:
            try:
                state = self.initial_state if self.initial_state is not None else self._default_initial_state
                self.backend.reset_state_vector(state)
                self.reset_seq += 1
                self.pending_command = None
                self.latest_command = None
                self.active = True
                obs = self.controller.read()
                self._publish_locked(obs)
                self._sync_viewer_locked()
            except Exception as error:
                self.active = False
                response.success = False
                response.message = f"Reset failed: {error}"
                self.get_logger().error(response.message)
            else:
                response.success = True
                response.message = f"seq={self.reset_seq} time_ns={self.time_ns} state_id={self.initial_state_id}"
        return response

    def _stop(self, request, response):
        del request
        with self._lock:
            self.active = False
            self.pending_command = None
        response.success = True
        response.message = "Simulation paused"
        return response

    def _resume(self, request, response):
        del request
        with self._lock:
            self.active = True
            obs = self.controller.read()
            self._publish_locked(obs)
        response.success = True
        response.message = f"Simulation resumed (seq={self.reset_seq} time_ns={self.time_ns})"
        return response

    def _on_joint_commands(self, msg: JointState) -> None:
        try:
            targets = joint_targets_from_message(msg)
        except Exception as error:
            self.get_logger().error(f"Rejected invalid /joint_commands: {error}")
            return
        cmd_stamp = stamp_ns(msg.header.stamp)
        cmd_frame = msg.header.frame_id
        with self._lock:
            self.latest_command = targets
            if not self.active or not self.lockstep:
                return
            if cmd_frame and cmd_frame != self._current_frame_id:
                return
            if cmd_stamp != self.time_ns:
                return
            self.pending_command = targets
            if not self.realtime:
                self._step_locked(self.pending_command)
                self.pending_command = None

    def _step_locked(self, targets: JointTargets | None) -> None:
        if targets is not None:
            self.controller.submit(targets)
        self.backend.advance(SUBSTEPS)
        self.time_ns += PERIOD_NS
        obs = self.controller.read()
        self._publish_locked(obs)
        self._sync_viewer_locked()
        if self.check_termination:
            root_z = float(self.backend.root_position[2])
            if root_z < MIN_ROOT_HEIGHT or abs(obs.projected_gravity[2] + 1.0) > MAX_GRAVITY_Z_ERROR:
                self.active = False
                self.pending_command = None
                self.get_logger().error(
                    f"Simulation terminated due to fall (root_z={root_z:.3f}, grav_z={obs.projected_gravity[2]:.3f})"
                )
                if self.policy_stop_client is not None and self.policy_stop_client.service_is_ready():
                    self.policy_stop_client.call_async(Trigger.Request())

    def _forward_viewer_inputs(self) -> None:
        if self.viewer is None:
            return
        toggle = self.viewer.take_playback_toggle()
        keys = self.viewer.take_teleop_keys()
        if self.driving:
            now = monotonic()
            velocity = None
            if toggle:
                velocity = (0.0, 0.0)
                self.teleop_keys.direction = (0, 0)
            else:
                for key in keys:
                    velocity = self.teleop_keys.apply(key, now)
            if velocity is not None:
                twist = Twist()
                twist.linear.x = float(velocity[0])
                twist.angular.z = float(velocity[1])
                self.cmd_vel_publisher.publish(twist)
        elif toggle:
            client = self.policy_stop_client if self.active else self.policy_play_client
            if client is not None and client.service_is_ready():
                client.call_async(Trigger.Request())

    def _tick(self) -> None:
        self._forward_viewer_inputs()
        with self._lock:
            if not self.active:
                self._sync_viewer_locked()
                return
            try:
                if self.lockstep:
                    if self.realtime and self.pending_command is not None:
                        cmd = self.pending_command
                        self.pending_command = None
                        self._step_locked(cmd)
                    else:
                        self._sync_viewer_locked()
                else:
                    self._step_locked(self.latest_command)
            except Exception as error:
                self.active = False
                self.pending_command = None
                self.get_logger().error(f"Simulation step failed: {error}")

    def _publish_locked(self, observation) -> None:
        clock = ClockMessage()
        clock.clock = ns_to_stamp(self.time_ns)
        self.clock_publisher.publish(clock)
        quat = tuple(map(float, self.backend.root_quaternion))
        joints, imu = observation_to_messages(observation, quat, self.time_ns, frame_id=self._current_frame_id)
        self.joint_publisher.publish(joints)
        self.imu_publisher.publish(imu)

    def _sync_viewer_locked(self) -> None:
        if self.viewer is not None and not self.viewer.sync(self.backend):
            self.close_viewer()
            self.get_logger().info("MuJoCo viewer closed")

    def close_viewer(self) -> None:
        if self.viewer is not None:
            self.viewer.close()
            self.viewer = None


def main():
    rclpy.init()
    node = SimulationNode()
    status = 0
    try:
        node.configure()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as error:
        if rclpy.ok():
            node.get_logger().fatal(f"Simulation failed: {error}")
            status = 1
    finally:
        node.close_viewer()
        node.destroy_node()
        rclpy.try_shutdown()
    return status
