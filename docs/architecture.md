# 工作空间架构

| 路径 | 职责 |
| --- | --- |
| `src/dog_controller` | 标准本体观测、关节和足端命令、后端协议、输入校验、实物标定零点偏置换算、纯 NumPy 运动学、独立键盘遥控节点、URDF |
| `src/dog_policy` | ONNX 校验与推理、观测历史、参考片段读取、步态参考生成、推理中心 ROS 节点、策略版本命令 |
| `src/dog_sim` | MJCF、MuJoCo 物理后端、可选 HTD-45H 单总延迟/响应仿真、纯仿真执行端节点与组合启动器 |
| `src/dog_hardware` | 实物执行端节点、标定换算、跪姿到站姿平滑过渡、IK 与舵机驱动协议边界 |
| `policies/deploy` | 用于推理的版本化 ONNX、策略清单和当前版本标记 |
| `motions/dog` | 默认播放片段和精简清单。完整动作库位于训练仓库 |
| `tests`、`docs/experiment_data` | 回归、ROS 验收、跨仓库对齐校验、实验脚本与逐片段数据 |

## 数据流（推理中心架构）

```mermaid
flowchart LR
    Teleop["外部控制: dog_teleop 键盘 / 仿真窗口按键"] -->|"/cmd_vel Twist"| Policy
    subgraph Policy["dog_policy 推理中心节点 (50 Hz)"]
        Ref["参考生成: Motion 片段 / Gait 步态"] --> Infer["观测历史 + ONNX 策略"]
    end
    Policy -->|"/joint_commands"| Sim["dog_sim: MuJoCo (200 Hz)"]
    Policy -->|"/joint_commands"| HW["dog_hardware: 标定偏置 + 舵机"]
    Sim -->|"/joint_states + /imu"| Policy
    HW -->|"/joint_states + /imu"| Policy
```

- **外部控制（路径 1）**：终端键盘节点 `dog_teleop` 或 MuJoCo 窗口按键只向 `/cmd_vel` 发布速度指令，直接进入 `dog_policy`，不直接驱动仿真。
- **推理中心（`dog_policy`）**：订阅 `/cmd_vel`、`/joint_states` 和 `/imu`，按分项、项内时间从旧到新排列 10 帧观测历史，结合 NPZ 参考片段或纯 NumPy 步态规划器运行 ONNX，发布 12 个规范关节目标 `/joint_commands`（单位弧度，以 URDF 训练零点为基准）。策略动作历史仍保存原始网络输出。
- **仿真与实物执行端（路径 2 / 3）**：`dog_sim` 和 `dog_hardware` 共享完全相同的 `/joint_commands` 与 `/joint_states + /imu` 话题接口，可无感切换。
- **双零点隔离**：URDF 与 MJCF 保持训练零点不动（大腿竖直、小腿膝轴至足端球心连线竖直向下）。实物跪姿零位（12 舵机 500 unit，小腿本体水平，对应模型角 −74.5° / −1.30 rad）与方向符号全部在 `dog_controller.calibration` 换算，实机机械/安全限位字段沿用 [HTD-45H 标定文档](htd45h/README.md) 保持待复核状态。

## ROS 接口

| 名称 | 类型 | 方向 / 行为 |
| --- | --- | --- |
| `/cmd_vel` | `geometry_msgs/msg/Twist` | 外部控制 → `dog_policy`（平面前向速度与偏航角速度） |
| `/joint_commands` | `sensor_msgs/msg/JointState` | `dog_policy` → `dog_sim` / `dog_hardware`（12 关节目标角，`header.stamp` 回填对应观测时间戳） |
| `/joint_states` | `sensor_msgs/msg/JointState` | `dog_sim` / `dog_hardware` → `dog_policy`（12 个规范关节名及位置、速度） |
| `/imu` | `sensor_msgs/msg/Imu` | `dog_sim` / `dog_hardware` → `dog_policy`（躯干姿态四元数与机体角速度） |
| `/clock` | `rosgraph_msgs/msg/Clock` | `dog_sim` 发布的累计仿真时间，重播后继续递增 |
| `/dog_policy/play` | `std_srvs/srv/Trigger` | 重置观测历史与仿真初态，从首帧开始推理 |
| `/dog_policy/stop` | `std_srvs/srv/Trigger` | 暂停推理并暂停仿真步进 |
| `/dog_sim/reset` | `std_srvs/srv/Trigger` | 仿真执行端重置物理状态并发布首帧观测 |
| `/dog_sim/stop` / `/dog_sim/resume` | `std_srvs/srv/Trigger` | 仿真执行端暂停或恢复物理步进 |

### 仿真同步模式

- **`sync:=lockstep`（默认）**：`dog_sim` 发布状态后等待时间戳与会话序号匹配的 `/joint_commands`，再推进 4 个 5 ms 物理子步（20 ms）。ROS 传输与推理耗时不计入仿真时间，默认片段在 baseline 模式下与进程内 `Episode` 逐帧一致。`realtime:=true` 时按 50 Hz 墙钟节拍显示，`realtime:=false` 时以最大速度确定性回放。
- **`sync:=free_run`**：`dog_sim` 与 `dog_policy` 各自按 50 Hz 墙钟独立步进，用于观察调度抖动与异步行为。
- 实机总延迟与舵机响应通过 `DOG_PROFILE` 和单一总延迟 `DOG_DELAY_MS`（训练默认 100 ms = 0.1 s）在仿真后端显式注入，详情见 [HTD-45H 仿真对齐说明](htd45h/simulation.md)。

## 速度遥控

`mode:=teleop` 使 `dog_policy` 使用持续步进的遥控会话。`dog_policy` 订阅 `/cmd_vel` 接收来自 `dog_teleop` 或仿真窗口的平面前向速度和偏航角速度。平移时，偏航命令在 ±0.05 rad/s 内会依据 `/imu` 姿态锁定当前躯干航向，偏航误差通过比例反馈修正规划器的转速参考。转向命令超出死区时交还给用户控制，停步会清除已锁定的航向。命令超时（0.65 s）后参考速度按限加速度降到零。步态规划器使用 `dog_controller.kinematics.DogGeometry`（基于 URDF 的纯 NumPy 正逆运动学，不依赖 MuJoCo）生成未来 10 帧参考，合成步态作为基准，策略输出经限幅后叠加为 `/joint_commands`。

## 镜像与迁移

镜像的构建上下文限定在 `docker/`，构建阶段安装 ROS 运行依赖。仿真容器通过 Compose 挂载整个工作空间，实物容器只读挂载 `dog_controller` 的代码、标定表和包描述、`dog_policy`、`dog_hardware` 和 ONNX 部署目录。实物挂载闭包不包含 URDF、网格、MJCF、动作库或原始 checkpoint，`DogGeometry.default()` 保证 `dog_policy` 在无 URDF 挂载的实物容器内也能运行步态规划。两个服务使用长驻开发容器，通过 `docker compose exec` 进入并手动启动 ROS 节点。首次缺少安装产物时用 `colcon` 构建挂载的包，产物保存在 `/opt/dog` 下的独立 Docker 命名卷中。

模型、动作以及权重来源和上游条款见 [机器人模型来源](../src/dog_controller/model/dog/SOURCE.md)、[实验报告](experiments.md) 和 [SuperMimic 许可原文](upstream_licenses/SuperMimic-MIT.txt)。
