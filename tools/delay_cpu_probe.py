"""仅供离线诊断。在训练仓库的 Python 环境中运行，参数为训练仓库绝对路径。"""

import argparse
import csv
import os
from pathlib import Path, PosixPath
import re
import sys

os.environ["CUDA_VISIBLE_DEVICES"] = "-1"
ROOT = Path(__file__).resolve().parents[1]
parser = argparse.ArgumentParser(description="CPU delay diagnostics for the dog checkpoints")
parser.add_argument("train", type=Path)
mode = parser.add_mutually_exclusive_group()
mode.add_argument("--mix", action="store_true")
mode.add_argument("--verify", action="store_true")
args = parser.parse_args()
TRAIN = args.train.resolve()
sys.path[:0] = [str(ROOT / "src" / x) for x in ("dog_controller", "dog_policy", "dog_sim")]
sys.path.insert(0, str(TRAIN / "src"))

import mujoco
import numpy as np
import torch
from mjlab.utils.buffers.delay_buffer import DelayBuffer
from supermimic.policy.nets import Policy, PolicyCfg
from supermimic.robots.dog import HOME, JOINT_NAMES
from supermimic.world_model.dynamics import DynamicsMLP
from supermimic.world_model.state_spec import StateSpec, StateSpecCfg
from dog_policy.motion import Motion
from dog_sim.backend import MujocoBackend
from dog_sim.htd45h import Response


def load(ms):
    path = TRAIN / f"logs/dog_colab_servo_{ms}ms_v1/ckpt_latest.pt"
    with torch.serialization.safe_globals([PosixPath]):
        ck = torch.load(path, map_location="cpu", weights_only=True, mmap=True)
    cfg = ck["config"]
    policy = Policy(PolicyCfg(**cfg["policy"]))
    policy.load_state_dict(ck["policy"])
    spec = StateSpec(StateSpecCfg(**cfg["world_model"]["state_spec"]), "cpu")
    dynamics = DynamicsMLP(37, 12, 17, out_dim=36)
    dynamics.load_state_dict({k.removeprefix("dynamics."): v for k, v in ck["wm"].items()
                              if k.startswith("dynamics.")})
    print("checkpoint", ms, ck["iteration"], "window", cfg["wm_trainer"]["window"],
          "horizon", cfg["policy_trainer"]["horizon"])
    return policy.eval(), spec, dynamics.eval()


def reset_probe():
    # 重放 reset 事件与命令重置的先后关系，仅验证缓冲区本身。
    torch.manual_seed(0)
    buf = DelayBuffer(36, 44, batch_size=16, hold_prob=1.0)
    ids = torch.arange(16)
    buf.reset(ids)
    buf.set_lags(torch.full_like(ids, 40), ids)
    print("after_event", buf.current_lags.tolist())
    buf.reset(ids)
    print("after_robot_reset", buf.current_lags.tolist())
    buf.append(torch.zeros(16, 12))
    buf.compute()
    print("after_compute", buf.current_lags.tolist())


def wm_probe(spec, dynamics, states, actions):
    # 固定初态与后续输入，仅在第一步扰动一个关节，测量模型的因果响应。
    s = torch.tensor(np.stack(states), dtype=torch.float32)
    a = torch.tensor(np.stack(actions))
    xi = torch.zeros(len(s), 17)
    xi[:, 0], xi[:, -1] = 0.8, 40
    x = spec.normalize_xi(xi)
    alt = s.clone()
    for j in range(16):
        u = a[:, j]
        v = u.clone()
        if j == 0:
            v[:, 1] += 0.2
        s = spec.integrate(s, dynamics(spec.canonical(s), u, x))
        alt = spec.integrate(alt, dynamics(spec.canonical(alt), v, x))
        if j in (0, 7, 9, 10, 15):
            err = (alt - s).abs()
            print("wm_delta", j+1, "n", len(s), "mean_max_dq", err[:, 7:19].amax(1).mean().item(),
                  "mean_max_domega", err[:, 22:25].amax(1).mean().item())


def yaw(q):
    w, x, y, z = np.asarray(q).T
    return np.arctan2(2*(w*z+x*y), 1-2*(y*y+z*z))


def reference_probe(clips):
    log = (TRAIN/"logs/dog_colab_servo_200ms_v1/train_colab.log").read_text(encoding="utf8")
    failed = set(re.findall(r"\s+(\w+)\s+ret .*?FAIL@\d+", log))
    assert len(failed) == 7 and failed <= clips.keys()
    groups = {True: [], False: []}
    for name, motion in clips.items():
        rate = np.diff(motion.position.astype(float), axis=0)[:20]*50
        speed = np.linalg.norm(motion.root_velocity_world[:20, :2], axis=1)
        turns = np.diff(np.unwrap(yaw(motion.root_quaternion)))[:20]*50
        row = [speed[0], speed.mean(), np.abs(turns).mean(), np.sqrt(np.mean(rate**2)),
               np.linalg.norm(motion.position[10]-motion.position[0]),
               100*(np.abs(rate) > np.deg2rad(333.33)).mean()]
        groups[name in failed].append(row)
        if name in failed or name+"_mirror" in failed:
            print("reference", name, np.round(row, 4))
    for key, values in groups.items():
        print("median", key, len(values), np.round(np.median(values, axis=0), 4))


def run(net, backend, clips, ms=200, shift=1, gain=1., threshold=True, probe=False,
        fill="first", extra="never", feedback=0., other=None, mix=0.):
    policy, spec, dynamics = net
    n = len(clips)
    model = backend.model
    assert np.array_equal(backend.qpos, np.arange(7, 19))
    assert np.array_equal(backend.actuators, np.arange(12))
    data = []
    for m in clips.values():
        backend.data = mujoco.MjData(model)
        backend.reset(m)
        data.append(backend.data)
    servo = Response(np, ms//5, True, .005)
    if fill != "first":
        q = np.stack([d.qpos[7:] for d in data])
        initial = {"zero": np.zeros_like(q), "pose": q, "home": np.broadcast_to(
            np.array([HOME[k] for k in JOINT_NAMES]), q.shape)}[fill]
        servo.step(initial, q)  # 模拟 reset 时没有物理积分的一次写入
    if not threshold:
        servo.threshold = 0.
    home = np.array([HOME[k] for k in JOINT_NAMES], np.float32)
    lengths = np.array([len(m) for m in clips.values()])
    hist = np.zeros((n, 10, 42), np.float32)
    prev = np.zeros((n, 12), np.float32)
    steps, xy, heading, hold, cap, total = np.zeros((6, n))
    fail = np.full(n, "", dtype="<U2")
    trajectories = []
    goals = [m.features for m in clips.values()]
    refs = np.array([np.column_stack((m.root_position, yaw(m.root_quaternion), m.gravity_body[:, 2]))
                     [np.minimum(np.arange(lengths.max())+1, len(m)-1)] for m in clips.values()])
    for t in range(lengths.max()):
        live = (fail == "") & (t < lengths)
        idx = np.flatnonzero(live)
        if not len(idx):
            break
        s = np.stack([np.concatenate((d.qpos, d.qvel)) for d in data])
        w, x, y, z = s[:, 3:7].T
        g = np.column_stack((2*(w*y-x*z), -2*(y*z+w*x), 2*(x*x+y*y)-1))
        hist[:, :-1] = hist[:, 1:].copy()
        hist[:, -1] = np.column_stack((s[:, 7:19]-home, s[:, 25:], s[:, 22:25], g, prev))
        if not t:
            hist[:] = hist[:, -1:]
        obs = np.concatenate([part.reshape(n, -1) for part in np.split(hist, [12, 24, 27, 30], 2)], 1)
        offsets = np.arange(10)+t+shift
        goal = np.stack([goals[i][np.minimum(offsets, lengths[i]-1)] for i in idx])
        if feedback and t:
            # 诊断上限，使用仿真真值。窗口中各帧同时加同一个有界速度残差。
            psi = yaw(s[idx, 3:7])
            e = refs[idx, t-1, :2] - s[idx, :2]
            ex = np.cos(psi)*e[:, 0] + np.sin(psi)*e[:, 1]
            ey = -np.sin(psi)*e[:, 0] + np.cos(psi)*e[:, 1]
            angle = (refs[idx, t-1, 3]-psi+np.pi) % (2*np.pi)-np.pi
            goal[:, :, 29] += np.clip(feedback*angle, -.6, .6)[:, None]
            goal[:, :, 30:32] += np.clip(feedback*np.stack([ex, ey], 1), -.2, .2)[:, None, :]
        inputs = torch.from_numpy(obs[idx]), torch.from_numpy(goal.reshape(len(idx), -1))
        action = policy(*inputs)
        if other is not None:
            # 两个网络都读取同一条原始动作历史，只在动作空间插值。
            weight = float(np.clip((t-20)/20, 0, 1)) if mix == "ramp" else mix
            action = torch.lerp(action, other(*inputs), weight)
        prev[idx] = action.numpy()
        if probe:
            trajectories.append((s, prev.copy()))
        target = home + .25 * gain * prev.astype(float)
        for j in range(4):
            last = servo.output.copy() if t+j else s[:, 7:19]
            accepted = servo.accepted.copy() if t+j else None
            ctrl = servo.step(target, s[:, 7:19])
            if t > ms//20:
                if j == 0:
                    hold += live * (servo.accepted == accepted).mean(1)
                    total += live
                cap += live * (np.abs(ctrl-last) >= servo.speed_step-1e-10).mean(1)/4
            for i in idx:
                data[i].ctrl[:] = ctrl[i]
                mujoco.mj_step(model, data[i])
        p = np.stack([d.qpos[:7] for d in data])
        ref = refs[:, t]
        steps += live
        xy += live * np.linalg.norm(p[:, :2]-ref[:, :2], axis=1)
        heading += live * np.abs((yaw(p[:, 3:])-ref[:, 3]+np.pi) % (2*np.pi)-np.pi)
        height = np.abs(p[:, 2]-ref[:, 2]) > .085
        tilt = np.abs(2*(p[:, 4]**2+p[:, 5]**2)-1-ref[:, 4]) > .5
        fail[live & height] = "H"
        fail[live & tilt] = "T"
        fail[live & tilt & height] = "HT"
        ended = live & ((t+1 == lengths) | height | tilt)
        if extra == "always" or (extra == "done" and ended.any()):
            servo.step(target, s[:, 7:19])  # 仅推进执行器，考察其他环境重置造成的影响
    print("test", ms, shift, gain, threshold, fill, extra, feedback, mix,
          "failed", (fail != "").sum(), "steps", int(steps.sum()),
          "xy_yaw_hold_cap", np.round([xy.sum()/steps.sum(), heading.sum()/steps.sum(),
                                      hold.sum()/total.sum(), cap.sum()/total.sum()], 6))
    for i, name in enumerate(clips):
        if fail[i] or probe:
            print("clip", name, int(steps[i]), fail[i] or "ok", round(xy[i]/steps[i], 4),
                  round(heading[i]/steps[i], 4), round(hold[i]/max(1, total[i]), 4))
    if probe:
        samples = [(i, t) for i in range(n) for t in range(15, int(steps[i])-15, 20)]
        wm_probe(spec, dynamics, [trajectories[t][0][i] for i, t in samples],
                 [[trajectories[t+j][1][i] for j in range(16)] for i, t in samples])


@torch.inference_mode()
def main():
    print("versions", sys.version.split()[0], torch.__version__, mujoco.__version__, np.__version__)
    reset_probe()
    os.environ["DOG_PROFILE"] = "baseline"  # 只在外层批量应用一次响应
    backend = MujocoBackend(ROOT/"src/dog_sim/model/dog.xml", ROOT/"src/dog_controller/model/dog/dog.urdf")
    folder = TRAIN/"data/npz/dog"
    home = np.array([HOME[k] for k in JOINT_NAMES], np.float32)
    with (folder/"manifest.csv").open(encoding="utf8") as f:
        clips = {r["name"]: Motion.load(folder/(r["name"]+".npz"), home) for r in csv.DictReader(f)
                 if r["keep"] == "1" and r["group"] == "holdout"}
    assert len(clips) == 62 and sum(map(len, clips.values())) == 13056
    reference_probe(clips)
    net = load(200)
    if args.verify:
        other = load(100)[0]
        for mix, feedback in ((.35, 0.), (.35, 1.), (0., 1.)):
            for ms in (180, 200, 220):
                run(net, backend, clips, ms=ms, other=other, mix=mix, feedback=feedback)
            run(net, backend, clips, other=other, mix=mix, feedback=feedback, fill="zero")
        return
    if args.mix:
        other = load(100)[0]
        for mix in (.5, .75, "ramp"):
            for ms in (200, 180, 220):
                run(net, backend, clips, ms=ms, other=other, mix=mix)
            run(net, backend, clips, other=other, mix=mix, fill="zero")
        return
    run(net, backend, clips, probe=True)
    for fill in ("zero", "pose", "home"):
        run(net, backend, clips, fill=fill)
    for extra in ("done", "always"):
        run(net, backend, clips, fill="zero", extra=extra)
    for feedback in (.5, 1.):
        run(net, backend, clips, feedback=feedback)
    for shift in (0, 3, 6):
        run(net, backend, clips, shift=shift)
    run(net, backend, clips, threshold=False)
    for gain in (.9, 1.1):
        run(net, backend, clips, gain=gain)
    for ms in (180, 220, 100):
        run(net, backend, clips, ms=ms)
    net = load(100)
    for ms in (100, 200):
        run(net, backend, clips, ms=ms)
        run(net, backend, clips, ms=ms, fill="zero")


if __name__ == "__main__":
    main()
