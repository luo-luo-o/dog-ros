"""交互式终端及窗口共用的平面速度键盘映射。"""

import os
import sys
import termios
import tty
from select import select

from .config import KEY_TIMEOUT, MAX_SPEED, MAX_YAW

MOVE = {
    "u": (1, 1), "i": (1, 0), "o": (1, -1),
    "j": (0, 1), "k": (0, 0), "l": (0, -1),
    "m": (-1, -1), ",": (-1, 0), ".": (-1, 1),
}
SCALE = {
    "q": (1.1, 1.1), "z": (0.9, 0.9),
    "w": (1.1, 1.0), "x": (0.9, 1.0),
    "e": (1.0, 1.1), "c": (1.0, 0.9),
}


class TeleopKeyState:
    """维护速度档位与最近方向，供终端遥控与仿真窗口按键共用。"""

    def __init__(self, speed: float = 0.14, turn: float = 0.40):
        self.speed = speed
        self.turn = turn
        self.direction = (0, 0)
        self.last_move = float("-inf")

    def apply(self, key: str, now: float) -> tuple[float, float]:
        key = key.lower()
        if key in SCALE:
            linear, yaw = SCALE[key]
            self.speed = min(MAX_SPEED, max(0.03, self.speed * linear))
            self.turn = min(MAX_YAW, max(0.10, self.turn * yaw))
            if now - self.last_move > KEY_TIMEOUT:
                self.direction = (0, 0)
        else:
            self.direction = MOVE.get(key, (0, 0))
            self.last_move = now
        return self.direction[0] * self.speed, self.direction[1] * self.turn


class Keyboard:
    def __init__(self):
        if not sys.stdin.isatty():
            raise RuntimeError("Keyboard teleop needs an interactive terminal")
        self.fd = sys.stdin.fileno()
        self.terminal = termios.tcgetattr(self.fd)
        self.state = TeleopKeyState()
        tty.setcbreak(self.fd)

    def read(self, now: float) -> tuple[float, float] | None:
        if not select([self.fd], [], [], 0)[0]:
            return None
        data = os.read(self.fd, 64)
        if not data:
            self.state.direction = (0, 0)
            return 0.0, 0.0
        velocity = (0.0, 0.0)
        for key in data.decode("ascii", errors="replace"):
            velocity = self.state.apply(key, now)
        return velocity

    def close(self) -> None:
        termios.tcsetattr(self.fd, termios.TCSADRAIN, self.terminal)
