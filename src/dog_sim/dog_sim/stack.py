"""并行拉起独立的 dog_sim 仿真执行端与 dog_policy 推理中心节点（可选键盘遥控节点）。"""

import argparse
import os
import signal
import subprocess
import sys
import time


def main():
    parser = argparse.ArgumentParser(description="Run dog_sim and dog_policy as separate ROS 2 nodes.")
    parser.add_argument("--mode", choices=("clip", "teleop"), default="clip")
    parser.add_argument("--sync", choices=("lockstep", "free_run"), default="lockstep")
    parser.add_argument("--viewer", choices=("true", "false"), default=os.environ.get("DOG_SIM_VIEWER", "false"))
    parser.add_argument("--preview", choices=("true", "false"), default="true")
    parser.add_argument("--policy-dir", default=os.environ.get("DOG_POLICY_DIR", "policies/deploy"))
    parser.add_argument("--motion-dir", default=os.environ.get("DOG_MOTION_DIR", "motions/dog"))
    parser.add_argument("--policy-version", default="")
    parser.add_argument("--clip", default="")
    parser.add_argument("--teleop", action="store_true", help="Also run terminal dog_controller teleop in teleop mode")
    args = parser.parse_args()

    sim_cmd = [
        sys.executable, "-c", "from dog_sim.node import main; raise SystemExit(main())",
        "--ros-args",
        "-p", f"mode:={args.mode}",
        "-p", f"sync:={args.sync}",
        "-p", f"viewer:={args.viewer}",
    ]
    policy_cmd = [
        sys.executable, "-c", "from dog_policy.node import main; raise SystemExit(main())",
        "--ros-args",
        "-p", f"mode:={args.mode}",
        "-p", f"sync:={args.sync}",
        "-p", f"preview:={args.preview}",
        "-p", f"auto_play:={'true' if (args.mode == 'teleop' or args.preview == 'true') else 'false'}",
        "-p", f"policy_dir:={args.policy_dir}",
        "-p", f"motion_dir:={args.motion_dir}",
    ]
    if args.policy_version:
        policy_cmd.extend(["-p", f"policy_version:={args.policy_version}"])
    if args.clip:
        policy_cmd.extend(["-p", f"clip:={args.clip}"])

    processes = [subprocess.Popen(sim_cmd), subprocess.Popen(policy_cmd)]
    if args.teleop or (args.mode == "teleop" and sys.stdin.isatty()):
        teleop_cmd = [sys.executable, "-c", "from dog_controller.teleop import main; raise SystemExit(main())"]
        processes.append(subprocess.Popen(teleop_cmd))

    def shutdown(*_):
        for proc in processes:
            if proc.poll() is None:
                proc.terminate()

    signal.signal(signal.SIGINT, shutdown)
    signal.signal(signal.SIGTERM, shutdown)

    status = 0
    try:
        while True:
            for proc in processes:
                code = proc.poll()
                if code is not None:
                    status = code
                    shutdown()
                    return status
            time.sleep(0.1)
    finally:
        shutdown()
        for proc in processes:
            try:
                proc.wait(timeout=5)
            except subprocess.TimeoutExpired:
                proc.kill()
                proc.wait()
    return status
