"""启动实物执行端节点：订阅 /joint_commands 并加载控制层标定，等待舵机与 IMU 协议接入。"""

import rclpy
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from sensor_msgs.msg import JointState

from dog_controller.calibration import Calibration
from dog_controller.config import TOPIC_JOINT_COMMANDS
from dog_controller.ros_messages import joint_targets_from_message

from .backend import HardwareBackend


class HardwareNode(Node):
    def __init__(self):
        super().__init__("dog_hardware")
        self.calibration = Calibration.load()
        self.backend = HardwareBackend(calibration=self.calibration)
        self._warned_command = False
        self.create_subscription(JointState, TOPIC_JOINT_COMMANDS, self._on_joint_commands, 10)
        self.get_logger().warning(
            "Hardware driver is pending (servo protocol, verified safe limits, IMU/servo feedback and control rate). "
            "Calibration loaded (500 unit zero, calf offset -74.5 deg); incoming /joint_commands will be validated only."
        )

    def _on_joint_commands(self, msg: JointState) -> None:
        try:
            targets = joint_targets_from_message(msg)
            units = self.backend.to_servo_units(targets, require_safe_limits=False)
        except Exception as error:
            self.get_logger().error(f"Rejected invalid /joint_commands: {error}")
            return
        if not self._warned_command:
            self._warned_command = True
            self.get_logger().info(
                f"Validated /joint_commands -> calibrated servo units {units} (dry-run; servo driver not attached)"
            )


def main():
    rclpy.init()
    node = HardwareNode()
    try:
        rclpy.spin(node)
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()
