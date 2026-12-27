"""共享模型约定、ROS 话题名及遥控限制。"""

LEGS = ("FL", "FR", "RL", "RR")
JOINT_NAMES = tuple(
    f"{leg}_{part}_joint" for leg in LEGS for part in ("hip", "thigh", "calf")
)
BODY_FRAME = "trunk"

TOPIC_CMD_VEL = "cmd_vel"
TOPIC_JOINT_STATES = "joint_states"
TOPIC_IMU = "imu"
TOPIC_JOINT_COMMANDS = "joint_commands"
TOPIC_CLOCK = "/clock"
TOPIC_SIM_INITIAL_STATE = "/dog_sim/initial_state"

MAX_SPEED = 0.22
MAX_YAW = 0.65
TELEOP_YAW_DEADBAND = 0.05
TELEOP_HEADING_GAIN = 1.8
KEY_TIMEOUT = 0.65
