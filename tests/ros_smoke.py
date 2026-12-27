"""在 ROS 2 Humble 容器内验证拆分后的 dog_policy + dog_sim 节点、锁步逐帧一致性及 /cmd_vel 链路。"""

import math
from pathlib import Path
import subprocess
import sys
import time

import numpy as np
import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import Imu, JointState
from std_srvs.srv import Trigger

from dog_controller.config import JOINT_NAMES
from dog_controller.ros_messages import stamp_ns
from dog_policy.bundle import PERIOD_NS, Bundle
from dog_policy.motion import Motion
from dog_sim.backend import MujocoBackend
from dog_sim.episode import Episode


ROOT = Path(__file__).resolve().parents[1]
DURATION = 100 * PERIOD_NS


def wait_until(node, condition, processes, timeout=15):
    deadline = time.monotonic() + timeout
    while not condition():
        for name, proc in processes:
            if proc.poll() is not None:
                raise RuntimeError(f"{name} exited early with status {proc.returncode}")
        if time.monotonic() >= deadline:
            raise TimeoutError("Timed out waiting for the ROS smoke test condition")
        rclpy.spin_once(node, timeout_sec=0.02)


def call(node, client, processes):
    future = client.call_async(Trigger.Request())
    wait_until(node, future.done, processes)
    response = future.result()
    if not response.success:
        raise RuntimeError(response.message)


def stop_processes(processes):
    for _, proc in processes:
        if proc.poll() is None:
            proc.terminate()
    for _, proc in processes:
        try:
            proc.wait(timeout=5)
        except subprocess.TimeoutExpired:
            proc.kill()
            proc.wait()


def reference_clip_trajectory():
    bundle = Bundle.load(ROOT / "policies/deploy", "dog-v2")
    motion = Motion.load(ROOT / "motions/dog" / f"{bundle.clip}.npz", bundle.home)
    backend = MujocoBackend(
        ROOT / "src/dog_sim/model/dog.xml",
        ROOT / "src/dog_controller/model/dog/dog.urdf",
    )
    episode = Episode(backend, bundle, motion)
    positions = [np.asarray(episode.play().position, dtype=np.float64)]
    while episode.running:
        positions.append(np.asarray(episode.step().position, dtype=np.float64))
    return np.stack(positions)


def test_clip_lockstep_and_equivalence():
    ns = "/dog_smoke"
    sim_proc = subprocess.Popen([
        sys.executable, "-c", "from dog_sim.node import main; raise SystemExit(main())",
        "--ros-args",
        "-r", "__node:=dog_sim_smoke",
        "-r", f"joint_states:={ns}/joint_states",
        "-r", f"imu:={ns}/imu",
        "-r", f"joint_commands:={ns}/joint_commands",
        "-r", f"cmd_vel:={ns}/cmd_vel",
        "-r", f"/clock:={ns}/clock",
        "-p", "viewer:=false",
        "-p", "sync:=lockstep",
        "-p", "realtime:=true",
        "-p", f"initial_state_topic:={ns}/initial_state",
        "-p", "policy_play_service:=/dog_policy_smoke/play",
        "-p", "policy_stop_service:=/dog_policy_smoke/stop",
    ])
    policy_proc = subprocess.Popen([
        sys.executable, "-c", "from dog_policy.node import main; raise SystemExit(main())",
        "--ros-args",
        "-r", "__node:=dog_policy_smoke",
        "-r", f"joint_states:={ns}/joint_states",
        "-r", f"imu:={ns}/imu",
        "-r", f"joint_commands:={ns}/joint_commands",
        "-r", f"cmd_vel:={ns}/cmd_vel",
        "-p", "policy_version:=dog-v2",
        "-p", "mode:=clip",
        "-p", "sync:=lockstep",
        "-p", "preview:=false",
        "-p", "auto_play:=false",
        "-p", "sim_reset_service:=/dog_sim_smoke/reset",
        "-p", "sim_stop_service:=/dog_sim_smoke/stop",
        "-p", f"sim_initial_state_topic:={ns}/initial_state",
    ])
    processes = [("dog_sim", sim_proc), ("dog_policy", policy_proc)]

    node = Node("dog_smoke_client")
    clocks, states, imus, commands = [], [], [], []
    node.create_subscription(Clock, f"{ns}/clock", clocks.append, 256)
    node.create_subscription(JointState, f"{ns}/joint_states", states.append, 256)
    node.create_subscription(Imu, f"{ns}/imu", imus.append, 256)
    node.create_subscription(JointState, f"{ns}/joint_commands", commands.append, 256)
    play = node.create_client(Trigger, "/dog_policy_smoke/play")
    stop = node.create_client(Trigger, "/dog_policy_smoke/stop")
    try:
        wait_until(
            node,
            lambda: play.service_is_ready()
            and stop.service_is_ready()
            and node.count_publishers(f"{ns}/clock")
            and node.count_publishers(f"{ns}/joint_states")
            and node.count_publishers(f"{ns}/imu")
            and node.count_publishers(f"{ns}/joint_commands"),
            processes,
        )
        call(node, play, processes)
        wait_until(node, lambda: clocks and stamp_ns(clocks[-1].clock) >= 3 * PERIOD_NS, processes)
        call(node, stop, processes)

        # 等待已发出消息送达，再确认暂停期间时钟冻结。
        for _ in range(8):
            rclpy.spin_once(node, timeout_sec=0.05)
        paused = stamp_ns(clocks[-1].clock)
        for _ in range(4):
            rclpy.spin_once(node, timeout_sec=0.05)
        assert stamp_ns(clocks[-1].clock) == paused, "Simulation time advanced while paused"

        replay_start_index = len(states)
        call(node, play, processes)
        expected_end = paused + DURATION
        wait_until(
            node,
            lambda: clocks and stamp_ns(clocks[-1].clock) == expected_end
            and states and stamp_ns(states[-1].header.stamp) == expected_end,
            processes,
        )
        # 确认到达末帧后不再继续推进。
        for _ in range(4):
            rclpy.spin_once(node, timeout_sec=0.05)
        assert stamp_ns(clocks[-1].clock) == expected_end

        timestamps = [stamp_ns(message.clock) for message in clocks]
        assert timestamps == sorted(timestamps), "Simulation time went backwards"
        assert all(value % PERIOD_NS == 0 for value in timestamps), "Simulation time did not align with policy period"
        assert len(imus) >= len(states) - 2 and len(commands) >= 100
        assert all(
            tuple(state.name) == JOINT_NAMES and len(state.position) == len(state.velocity) == 12
            and all(map(math.isfinite, [*state.position, *state.velocity]))
            for state in states
        ), "Invalid joint feedback"

        # 逐帧对比拆分后的 ROS 轨迹与原进程内 Episode 轨迹。
        replay_states = [s for s in states[replay_start_index:] if s.header.frame_id == states[-1].header.frame_id]
        expected_positions = reference_clip_trajectory()
        assert len(replay_states) == len(expected_positions) == 101, f"Expected 101 states, got {len(replay_states)}"
        actual_positions = np.array([s.position for s in replay_states], dtype=np.float64)
        max_diff = float(np.max(np.abs(actual_positions - expected_positions)))
        assert max_diff <= 1e-6, f"Split ROS trajectory diverged from in-process Episode: max_diff={max_diff}"
        return max_diff
    finally:
        node.destroy_node()
        stop_processes(processes)


def test_teleop_cmd_vel_routing():
    ns = "/dog_smoke_teleop"
    sim_proc = subprocess.Popen([
        sys.executable, "-c", "from dog_sim.node import main; raise SystemExit(main())",
        "--ros-args",
        "-r", "__node:=dog_sim_teleop_smoke",
        "-r", f"joint_states:={ns}/joint_states",
        "-r", f"imu:={ns}/imu",
        "-r", f"joint_commands:={ns}/joint_commands",
        "-r", f"cmd_vel:={ns}/cmd_vel",
        "-r", f"/clock:={ns}/clock",
        "-p", "viewer:=false",
        "-p", "mode:=teleop",
        "-p", "sync:=lockstep",
        "-p", "realtime:=false",
        "-p", f"initial_state_topic:={ns}/initial_state",
    ])
    policy_proc = subprocess.Popen([
        sys.executable, "-c", "from dog_policy.node import main; raise SystemExit(main())",
        "--ros-args",
        "-r", "__node:=dog_policy_teleop_smoke",
        "-r", f"joint_states:={ns}/joint_states",
        "-r", f"imu:={ns}/imu",
        "-r", f"joint_commands:={ns}/joint_commands",
        "-r", f"cmd_vel:={ns}/cmd_vel",
        "-p", "policy_version:=dog-v2",
        "-p", "mode:=teleop",
        "-p", "sync:=lockstep",
        "-p", "auto_play:=true",
        "-p", "sim_reset_service:=/dog_sim_teleop_smoke/reset",
        "-p", "sim_stop_service:=/dog_sim_teleop_smoke/stop",
        "-p", f"sim_initial_state_topic:={ns}/initial_state",
    ])
    processes = [("dog_sim", sim_proc), ("dog_policy", policy_proc)]
    node = Node("dog_smoke_teleop_client")
    states = []
    node.create_subscription(JointState, f"{ns}/joint_states", states.append, 256)
    cmd_pub = node.create_publisher(Twist, f"{ns}/cmd_vel", 10)
    try:
        wait_until(
            node,
            lambda: len(states) >= 10 and node.count_subscribers(f"{ns}/cmd_vel") >= 1,
            processes,
        )
        twist = Twist()
        twist.linear.x = 0.14
        twist.angular.z = 0.0
        before = len(states)
        for _ in range(5):
            cmd_pub.publish(twist)
            rclpy.spin_once(node, timeout_sec=0.05)
        wait_until(node, lambda: len(states) >= before + 25, processes)
        delta = np.max(np.abs(np.subtract(states[-1].position, states[before].position)))
        assert delta > 1e-2, f"Robot did not move under /cmd_vel -> dog_policy -> dog_sim (delta={delta})"
    finally:
        node.destroy_node()
        stop_processes(processes)


def test_free_run_smoke():
    ns = "/dog_smoke_free"
    sim_proc = subprocess.Popen([
        sys.executable, "-c", "from dog_sim.node import main; raise SystemExit(main())",
        "--ros-args",
        "-r", "__node:=dog_sim_free_smoke",
        "-r", f"joint_states:={ns}/joint_states",
        "-r", f"imu:={ns}/imu",
        "-r", f"joint_commands:={ns}/joint_commands",
        "-r", f"cmd_vel:={ns}/cmd_vel",
        "-r", f"/clock:={ns}/clock",
        "-p", "viewer:=false",
        "-p", "mode:=clip",
        "-p", "sync:=free_run",
        "-p", f"initial_state_topic:={ns}/initial_state",
    ])
    policy_proc = subprocess.Popen([
        sys.executable, "-c", "from dog_policy.node import main; raise SystemExit(main())",
        "--ros-args",
        "-r", "__node:=dog_policy_free_smoke",
        "-r", f"joint_states:={ns}/joint_states",
        "-r", f"imu:={ns}/imu",
        "-r", f"joint_commands:={ns}/joint_commands",
        "-r", f"cmd_vel:={ns}/cmd_vel",
        "-p", "policy_version:=dog-v2",
        "-p", "mode:=clip",
        "-p", "sync:=free_run",
        "-p", "auto_play:=true",
        "-p", "sim_reset_service:=/dog_sim_free_smoke/reset",
        "-p", "sim_stop_service:=/dog_sim_free_smoke/stop",
        "-p", f"sim_initial_state_topic:={ns}/initial_state",
    ])
    processes = [("dog_sim", sim_proc), ("dog_policy", policy_proc)]
    node = Node("dog_smoke_free_client")
    clocks, commands = [], []
    node.create_subscription(Clock, f"{ns}/clock", clocks.append, 128)
    node.create_subscription(JointState, f"{ns}/joint_commands", commands.append, 128)
    try:
        wait_until(node, lambda: len(clocks) >= 15 and len(commands) >= 10, processes)
    finally:
        node.destroy_node()
        stop_processes(processes)


def main():
    rclpy.init()
    try:
        max_diff = test_clip_lockstep_and_equivalence()
        test_teleop_cmd_vel_routing()
        test_free_run_smoke()
        print(
            "ROS smoke test passed: split dog_policy + dog_sim lockstep, free_run, play/pause/replay, "
            f"frame-by-frame equivalence (max_diff={max_diff:.2e}), and /cmd_vel teleop routing"
        )
    finally:
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()
