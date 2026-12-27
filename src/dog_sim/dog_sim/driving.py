"""持续步进的速度控制进程内会话，复用 dog_policy.runner.PolicyRunner。"""

from dog_controller.interfaces import RobotObservation
from dog_policy.bundle import PERIOD_NS, Bundle
from dog_policy.gait import _resolve_geometry
from dog_policy.runner import PolicyRunner

from .backend import MujocoBackend
from .config import PHYSICS_STEP_NS, SUBSTEPS
from .episode import Episode


class DrivingEpisode(Episode):
    def __init__(self, backend: MujocoBackend, bundle: Bundle):
        if SUBSTEPS * PHYSICS_STEP_NS != PERIOD_NS:
            raise ValueError("Physics timestep and policy period do not match")
        self.backend = backend
        self.controller = None
        from dog_controller.controller import Controller
        self.controller = Controller(backend)
        self.runner = PolicyRunner(bundle, mode="teleop", geometry=_resolve_geometry(backend))
        self.tracker = self.runner.tracker
        self.gait = self.runner.gait
        self.motion = self.runner.motion
        self.running = False
        self.frame = 0
        self.time_ns = 0

    @property
    def requested_yaw(self) -> float:
        return self.runner.requested_yaw

    @property
    def heading_target(self) -> float | None:
        return self.runner.heading_target

    def set_velocity(self, linear: float, yaw: float) -> None:
        self.runner.set_velocity(linear, yaw)

    def step(self) -> RobotObservation:
        if not self.running:
            raise RuntimeError("Driving is paused")
        observation = self.controller.read()
        quat = tuple(map(float, self.backend.root_quaternion))
        targets = self.runner.step(observation, quat, check_gravity=False)
        return self._advance(targets, self.gait.height, -1.0, stop_at_end=False)
