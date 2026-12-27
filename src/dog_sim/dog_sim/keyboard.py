"""兼容导出：键盘映射已迁至 dog_controller.keyboard。"""

from dog_controller.config import KEY_TIMEOUT
from dog_controller.keyboard import MOVE, SCALE, Keyboard, TeleopKeyState

__all__ = ["KEY_TIMEOUT", "MOVE", "SCALE", "Keyboard", "TeleopKeyState"]
