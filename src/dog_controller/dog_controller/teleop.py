"""独立键盘遥控 ROS 2 节点，只向推理节点发布 /cmd_vel。"""

from time import monotonic

import rclpy
from geometry_msgs.msg import Twist
from rclpy.clock import Clock, ClockType
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node

from .config import KEY_TIMEOUT, TOPIC_CMD_VEL
from .keyboard import Keyboard


class TeleopNode(Node):
    def __init__(self):
        super().__init__("dog_teleop")
        self.publisher = self.create_publisher(Twist, TOPIC_CMD_VEL, 10)
        self.keyboard = Keyboard()
        self.linear = 0.0
        self.yaw = 0.0
        self.last_key = float("-inf")
        self.active = False
        self.create_timer(0.02, self._tick, clock=Clock(clock_type=ClockType.STEADY_TIME))
        self.get_logger().info(
            "Teleop ready (publishing to /cmd_vel): u i o / j k l / m , .   "
            "Space or k: stop. q/z: speed; w/x: linear; e/c: turn. Ctrl+C: exit."
        )

    def _publish(self, linear: float, yaw: float) -> None:
        msg = Twist()
        msg.linear.x = float(linear)
        msg.angular.z = float(yaw)
        self.publisher.publish(msg)

    def _tick(self) -> None:
        now = monotonic()
        keys = self.keyboard.read(now)
        if keys is not None:
            self.linear, self.yaw = keys
            self.last_key = now
            self.active = self.linear != 0.0 or self.yaw != 0.0
            self._publish(self.linear, self.yaw)
        elif self.active and now - self.last_key > KEY_TIMEOUT:
            self.linear = 0.0
            self.yaw = 0.0
            self.active = False
            self._publish(0.0, 0.0)

    def close(self) -> None:
        self.keyboard.close()


def main():
    rclpy.init()
    node = None
    status = 0
    try:
        node = TeleopNode()
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    except Exception as error:
        print(f"Teleop failed: {error}")
        status = 1
    finally:
        if node is not None:
            node.close()
            node.destroy_node()
        rclpy.try_shutdown()
    return status
