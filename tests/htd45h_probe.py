"""在同一容器内比较默认片段在 baseline、timing 和 servo 模式下的误差，并单独计时 ONNX 调用。"""
import os
from pathlib import Path
from time import perf_counter_ns
from unittest.mock import patch

import numpy as np

from dog_policy.bundle import Bundle
from dog_policy.motion import Motion
from dog_sim.backend import MujocoBackend
from dog_sim.episode import Episode


def main():
    bundle = Bundle.load(Path("policies/deploy"), "dog-v2")
    motion = Motion.load(Path("motions/dog") / (bundle.clip + ".npz"), bundle.home)
    x, y = np.zeros((1, 420), np.float32), np.zeros((1, 340), np.float32)
    times = []
    for _ in range(2100):
        start = perf_counter_ns()
        bundle.infer(x, y)
        times.append((perf_counter_ns() - start) / 1e6)
    print("inference_ms p50 p95 p99", np.percentile(times[100:], [50, 95, 99]))
    delay_ms = os.getenv("DOG_DELAY_MS", "100")
    for mode in ("baseline", "timing", "servo"):
        with patch.dict(os.environ, {"DOG_PROFILE": mode, "DOG_DELAY_MS": delay_ms}):
            backend = MujocoBackend(Path("src/dog_sim/model/dog.xml"),
                                    Path("src/dog_controller/model/dog/dog.urdf"))
            episode = Episode(backend, bundle, motion)
            episode.play()
            errors = []
            lag = backend.response.lag if backend.response else 0
            try:
                while episode.running:
                    obs = episode.step()
                    errors.append(np.subtract(obs.position, motion.position[min(episode.frame, len(motion) - 1)]))
            except RuntimeError as exc:
                if not str(exc).startswith("Root height or orientation error"):
                    raise
                print(mode, "terminated", exc, "lag_steps", lag)
            else:
                print(mode, "completed", episode.frame, "lag_steps", lag,
                      "joint_rmse_rad", np.sqrt(np.mean(np.square(errors))))


if __name__ == "__main__":
    main()
