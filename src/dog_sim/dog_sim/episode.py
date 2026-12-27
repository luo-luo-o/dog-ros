"""以固定周期在进程内执行参考片段，用于离线回归与等价性校验。"""

from dog_controller.controller import Controller
from dog_controller.interfaces import RobotObservation
from dog_policy.bundle import PERIOD_NS, Bundle
from dog_policy.motion import Motion
from dog_policy.runner import PolicyRunner

from .backend import MujocoBackend
from .config import MAX_GRAVITY_Z_ERROR, MAX_HEIGHT_ERROR, PHYSICS_STEP_NS, SUBSTEPS


class Episode:
    def __init__(self, backend: MujocoBackend, bundle: Bundle, motion: Motion):
        if SUBSTEPS * PHYSICS_STEP_NS != PERIOD_NS:
            raise ValueError("Physics timestep and policy period do not match")
        self.backend = backend
        self.controller = Controller(backend)
        self.runner = PolicyRunner(bundle, mode="clip", motion=motion)
        self.tracker = self.runner.tracker
        self.motion = motion
        self.running = False
        self.frame = 0
        self.time_ns = 0

    def play(self) -> RobotObservation:
        self.running = False
        self.backend.reset(self.motion)
        self.runner.reset()
        self.frame = 0
        observation = self.controller.read()
        self.running = True
        return observation

    def stop(self) -> None:
        self.running = False
        self.runner.stop()

    def step(self) -> RobotObservation:
        if not self.running:
            raise RuntimeError("Playback is paused")
        frame = self.frame
        observation = self.controller.read()
        targets = self.runner.step(observation, tuple(map(float, self.backend.root_quaternion)), check_gravity=False)
        if targets is None:
            self.stop()
            raise RuntimeError("Playback is paused")
        return self._advance(
            targets,
            float(self.motion.root_position[frame, 2]),
            float(self.motion.gravity_body[frame, 2]),
            stop_at_end=True,
        )

    def _advance(self, targets, reference_height: float, reference_gravity_z: float, *, stop_at_end: bool) -> RobotObservation:
        self.controller.submit(targets)
        self.backend.advance(SUBSTEPS)
        self.frame += 1
        self.time_ns += PERIOD_NS
        observation = self.controller.read()
        height_error = abs(self.backend.root_position[2] - reference_height)
        gravity_error = abs(observation.projected_gravity[2] - reference_gravity_z)
        if height_error > MAX_HEIGHT_ERROR or gravity_error > MAX_GRAVITY_Z_ERROR:
            self.stop()
            raise RuntimeError(f"Root height or orientation error exceeded the limit at frame {self.frame}")
        if stop_at_end and self.frame == len(self.motion):
            self.stop()
        return observation
