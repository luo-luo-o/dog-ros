# 机器狗 ROS 2 控制

## 仿真

在 Linux 桌面或 Windows 的 WSL2 发行版终端进入工作空间，执行下面的命令。Linux 桌面需要 X11 或 XWayland、`xauth` 和 Docker Compose。Windows 环境见下方说明。

```bash
./docker/sim.sh
```

脚本为当前桌面配置 X11 并复用已有容器，镜像只在本地缺失时构建。默认通过 `ros2 run dog_sim stack` 同时拉起两个独立的 ROS 2 节点：`dog_sim`（MuJoCo 仿真执行端）与 `dog_policy`（ONNX 推理中心），两者完全通过 ROS 话题通信。打开窗口后，`dog-v2` 策略自动循环播放约 2 秒的默认转向步。点击窗口后按 **空格** 经由 `/dog_policy/stop` 和 `/dog_policy/play` 暂停或重播。回到终端按 Ctrl+C 退出，开发容器继续运行。

需要交互式 Bash 时运行 `./docker/sim.sh bash`。修改源码后，用 `./docker/sim.sh --build bash` 在同一容器内更新 ROS 安装产物。从 Bash 手动分开启动各个节点可用下面的命令：

```bash
# 终端 1：纯仿真执行端（支持 sync:=lockstep 或 sync:=free_run）
ros2 run dog_sim simulate --ros-args -p viewer:=false

# 终端 2：推理中心节点（读取默认片段并向 /joint_commands 发布关节目标）
ros2 run dog_policy infer --ros-args -p mode:=clip -p preview:=false

# 终端 3（可选）：触发单次播放或暂停
ros2 service call /dog_policy/play std_srvs/srv/Trigger {}
ros2 service call /dog_policy/stop std_srvs/srv/Trigger {}
```

也可以一键以独立多进程方式拉起仿真与推理节点：

```bash
ros2 run dog_sim stack --viewer false --preview false
```

没有桌面会话时，用 `DOG_SIM_VIEWER=false ./docker/sim.sh bash` 进入无窗口环境。完整话题与服务见 [架构说明](docs/architecture.md)。

### Windows 上的 WSL2 和 WSLg

在 PowerShell 中用 `wsl.exe --list --verbose` 确认发行版运行在 WSL2。图形模式使用 WSL 自带的 WSLg，可用 `wsl.exe --update` 更新。Docker 可以使用发行版内的 Docker Engine 和 Compose 插件，也可以使用开启了该发行版 WSL 集成的 Docker Desktop（WSL2 后端）。先在发行版中确认 `docker version` 和 `docker compose version` 可用。[WSLg 安装说明](https://learn.microsoft.com/en-us/windows/wsl/tutorials/gui-apps) · [Docker Desktop WSL2 设置](https://docs.docker.com/desktop/features/wsl/)

以 `E:\codes-GitHub\dog-ros` 为例，从 WSL2 的 Bash 启动仿真。

```bash
cd /mnt/e/codes-GitHub/dog-ros
./docker/sim.sh
```

也可以在仓库目录下的 PowerShell 中运行 `wsl.exe -d Ubuntu -- ./docker/sim.sh`，将 `Ubuntu` 替换为实际发行版名称。脚本使用 WSLg 设置的 `DISPLAY` 和 `/mnt/wslg/.X11-unix` 的 X11 套接字，MuJoCo 用软件 OpenGL 渲染。

### 键盘遥控

首次更新源码时，在工作空间根目录运行以下命令。它在原容器内部构建 ROS 包，再拉起独立的仿真端、推理端和键盘遥控节点：

```bash
./docker/sim.sh --build ros2 run dog_sim stack --mode teleop --teleop
```

也可以在三个终端分别运行 `ros2 run dog_sim simulate --ros-args -p mode:=teleop`、`ros2 run dog_policy infer --ros-args -p mode:=teleop` 和 `ros2 run dog_controller teleop`。外部键盘（或聚焦仿真窗口时的按键）只向 `/cmd_vel` 发布 `Twist`，由 `dog_policy` 接收并生成 `/joint_commands`，不会直接驱动仿真。按键布局参考 [teleop_twist_keyboard](https://github.com/ros2/teleop_twist_keyboard)：

```text
u  i  o
j  k  l
m  ,  .
```

- `i` 前进，`,` 后退，`j / l` 左右转，四角键边走边转。
- `k` 或空格回到站立。松键或命令中断约 0.65 秒后自动停步。
- `q / z` 调整整体速度，`w / x` 调整线速度，`e / c` 调整转速。Ctrl+C 退出。

直行或后退时，转向命令绝对值不超过 0.05 rad/s 会依据 `/imu` 姿态锁定当前航向；超过死区可手动转向，回到死区后锁定新朝向；停步释放锁定。

### 其他动作

ROS 工作空间自带默认片段。要在已有容器里试播其他片段，可把选中的单个 NPZ 放到已挂载的开发区，由 `dog_policy` 读取：

```bash
clip=ai4a_D1_004_KAN01_001_s0
install -D "$HOME/workspace/supermimic-quadruped/data/npz/dog/$clip.npz" ".docker-runtime/motions/$clip.npz"
./docker/sim.sh ros2 run dog_sim stack \
  --motion-dir /workspace/.docker-runtime/motions --clip "$clip"
```

## 节点和安装目录

- 遥控节点 `/dog_teleop` 入口是 [teleop.py](src/dog_controller/dog_controller/teleop.py)（`ros2 run dog_controller teleop`）。
- 推理节点 `/dog_policy` 入口是 [node.py](src/dog_policy/dog_policy/node.py)（`ros2 run dog_policy infer`）。
- 仿真执行端 `/dog_sim` 入口是 [node.py](src/dog_sim/dog_sim/node.py)（`ros2 run dog_sim simulate`）。
- 实物执行端 `/dog_hardware` 入口是 [node.py](src/dog_hardware/dog_hardware/node.py)（`ros2 run dog_hardware hardware`），已接入控制层零点偏置换算（500 unit 跪姿零位、小腿 −74.5° 偏置），等待舵机协议与安全限位复核。
- 源码挂载到 `/workspace/src`。两个服务通过各自的 Docker 命名卷将 `build`、`install` 和 `log` 保留在容器内的 `/opt/dog`。

## 策略、延迟仿真与验收

在仿真容器的 Bash 中管理策略或执行回归：

```bash
ros2 run dog_policy policy list
ros2 run dog_policy policy check dog-v2
ros2 run dog_policy policy activate dog-v2
python3 -m unittest discover -s tests -v
python3 tests/ros_smoke.py
python3 tests/check_training_alignment.py ../supermimic-quadruped
```

延迟与舵机响应仿真使用统一环境变量 `DOG_PROFILE=baseline|timing|servo` 与单一总延迟 `DOG_DELAY_MS`（训练默认 100 ms = 0.1 s），详见 [HTD-45H 仿真对齐说明](docs/htd45h/simulation.md) 与 [标定文档](docs/htd45h/README.md)。

离线复现 ID6 单次阶跃时，按[滞后标定结果](docs/htd45h/README.md#id6-阶跃滞后)取基础等效滞后 0.15 s。总等效滞后为指令运动时长加 0.15 s。例如，250 ms 指令对应 400 ms 总延迟。该估计不自动改变训练默认值。

实物检查从宿主机运行以下命令，等构建完成后进入容器：

```bash
docker compose up -d --no-recreate hardware
docker compose logs --tail 30 hardware
docker compose exec hardware dog-ros-entrypoint bash
```

在容器内执行 `ros2 run dog_policy policy check` 或 `ros2 run dog_hardware hardware`。实物待办见 [TODO](TODO)。
