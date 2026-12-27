"""兼容导出：步态参考生成已迁至 dog_policy.gait。"""

from dog_controller.config import MAX_SPEED, MAX_YAW
from dog_policy.gait import DT, FREQUENCY, STANCE_RATIO, STEP_HEIGHT, Gait

__all__ = ["DT", "FREQUENCY", "STANCE_RATIO", "STEP_HEIGHT", "MAX_SPEED", "MAX_YAW", "Gait"]
