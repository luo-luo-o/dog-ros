# 机器狗高延迟舵机仿真训练与闭环控制实验记录（初版）

> **文档状态**：初版草稿（v0.1）  
> **记录周期**：2026-11-18 ～ 2026-12-29  
> **涉及仓库**：
> - 部署与仿真仓库：`dog-ros`（当前分支 `feat/servo-200ms-eval`，最新提交 `ed5a665`）
> - 训练仓库：`SuperMimic-Quadruped-dog`（`dog/my-dog@4f9e1e78`、`dog/fix-delay-clock-wm@97535d67`）
> - 云端产物归档：`luo-luo-o/dog-colab-artifacts`（私有 GitHub Releases）

---

## 1. 实验背景与研究问题

1. **工程目标**：将基于世界模型（World Model + 想象强化学习）的四足动作模仿策略（SuperMimic）迁移至自研 12 自由度舵机机器狗（HTD-45H），在 ROS 2 Humble + MuJoCo 闭环仿真中验证其对真实执行器延迟与非线性的适应能力，为后续实机部署提供可复现基线。
2. **核心矛盾**：
   - 原始基线策略 `dog-v2` 在无延迟理想位置执行器下表现优异（62 条留出集 0 失败，`xy 0.120 m / yaw 0.109 rad`），但实测 HTD-45H 舵机（ID6 阶跃标定第 6 版）存在明显执行滞后与一阶低通特性（量化 `0.257142857°/unit`、启动阈值 `4 unit`、局部稳态增益 `K = 0.70`、时间常数 `T = 0.10 s`、最大角速度 `333.33°/s`，基础等效滞后 `L_s = 0.15 s`，实测总延迟约 `0.2 s`）。
   - 直接将总延迟提高到 `0.2 s` 后，初版重训策略 `dog-v3-servo-200ms` 仍出现训练端 **7/62 失败**、偏航漂移翻倍（`0.594 rad`）与跨工况震荡。
3. **本阶段核心问题**：
   - 0.2 s 延迟下的提前跌倒与慢性漂移，究竟源自策略能力上限、训练仿真时序缺陷，还是世界模型因果错配？
   - 在不改变部署侧 ONNX 输入输出接口（`420 / 340 → 12`，20 ms 周期）的前提下，能否通过修复执行器时钟与对齐世界模型输入消除失败并显著压低漂移？

---

## 2. 实验平台、模型与评测协议

### 2.1 软硬件与仿真参数
| 项目 | 训练侧（Colab / `mjlab`） | 部署仿真侧（`dog-ros` 容器） |
| --- | --- | --- |
| 运行环境 | Google Colab A100-SXM4（40 GB / 80 GB），`mjlab 1.6.0` + `mujoco_warp` | Windows WSL2 + Docker Compose，ROS 2 Humble，Python `3.10.12`，MuJoCo `3.3.7`，ONNX Runtime `1.20.1`（CPU 单线程） |
| 控制与物理周期 | 策略 `20 ms`（50 Hz），物理子步 `5 ms`（200 Hz，4 子步/控制步） | 与训练侧一致（`100 ms = 20` 子步，`200 ms = 40` 子步） |
| 数据集 | 462 条狗动作库（`dog_npz.tar`，`train 314 / hard 86 / holdout 62`，共 `130,416` 帧） | 工作空间随附默认片段 `ai4a_D1_ex03_KAN02_012_s20.npz`（100 帧），留出集 62 条（`13,056` 帧）只读挂载 |
| 执行器三档工况 | `baseline`（0 ms）/ `timing`（纯队列延迟）/ `servo`（延迟 + 量化 + 阈值 + `K=0.70, T=0.10 s` + 限速） | 复用同源 `htd45h.py` 响应模型，环境变量 `DOG_PROFILE` / `DOG_DELAY_MS` 对齐 |
| ONNX 契约 | 导出校验 `atol=1e-5, rtol=1e-4` | `obs_history [1, 420]` + `goal [1, 340]` → `action [1, 12]`，`action_scale = 0.25` |

### 2.2 固定共享资产哈希（SHA-256）
- `src/dog_sim/model/dog.xml`：`925ff6cd6e7a75cb45fd369c45f970ef687056976c13fe598303b1a68e4bb1ed`
- `src/dog_controller/model/dog/dog.urdf`：`ef7b0e3c3c6500ffe3bc3707caf3122a9068dd0e879f24dbb0090d4c9f2fbd9f`
- `motions/dog/ai4a_D1_ex03_KAN02_012_s20.npz`：`001a26d9f1e8a19c536f2893a7867d43f94aeee2e5f32843d4b2d741764ea1b1`
- `docs/htd45h/parameters.json`：`4987ceca2dbaa9a4eda5f3eaf3e6e25a9de5c02688aac60820e319a1d48d52bd`
- `dog_npz.tar`（训练动作包）：`f9f32e52c7bc02c6ebb5bdae0c8cc1efaedb90a332d248ce711cd05f07ad874d`

---

## 3. 实验历程与分阶段记录

### 实验阶段 E0：原始基线迁移与容器架构验收（2026-11-18 ～ 2026-12-27）
- **目的**：建立 ROS 2 Humble 推理/仿真拆分节点架构，完成 `dog-v2` 策略迁移、HTD-45H 第 5/6 版离线标定与单一总延迟对齐。
- **关键变更**：
  - 拆分 `dog_policy`（推理中心）与 `dog_sim`（纯物理执行），双零点隔离（URDF 保持训练零点，实物跪姿 500 unit 对应小腿 −74.5° 偏置放控制层）。
  - 实现训练侧与 ROS 侧同源的 `baseline / timing / servo` 执行器响应模型。
- **结果**：
  - `dog-v2` 在训练端 62 条留出集 0 失败（`mean 0.8620`, `xy 0.079 m`, `yaw 0.087 rad`），容器内全量 462 条完成 460/462，留出集 `baseline_0ms` 62/62（`xy 0.120 m / yaw 0.109 rad / jrmse 0.098 rad`）。
  - 拆分节点 `lockstep` 与进程内 `Episode` 逐帧一致（`max_diff = 0.00e+00`），`unittest` 13/13 与跨仓对齐校验通过。

### 实验阶段 E1：Colab V3 系列训练——从 0 ms 到 100 ms / 200 ms 延迟探索（2026-12-28 ～ 2026-12-29）
- **目的**：在 Colab A100-40GB（`num_envs=8192, wm_batch=4096, policy_batch=8192`, 10,000 iter, seed 0）上依次训练 `baseline (0 ms)`、`timing (100 ms)`、`servo (100 ms)` 及 `servo (180–220 ms)` 四版策略，评估对高延迟舵机的适应性。
- **训练端 62 条 holdout 结果**：
  | 运行名称 / 部署包 | 工况 (`profile / delay`) | `it 10000` `train_ret` | `wm nse1 / nse8` | 失败数 | mean / weighted 回报 | `xy / yaw` 漂移 |
  | --- | --- | ---: | ---: | ---: | ---: | ---: |
  | `dog_colab_v1` / `dog-v3-baseline` | `baseline / 0 ms` | `0.726` | `0.0082 / 0.0187` | 0 / 62 | `0.8077 / 0.8139` | `0.138 m / 0.122 rad` |
  | `dog_colab_timing_100ms_v1` / `dog-v3-timing-100ms` | `timing / 100 ms` | `0.484` | `0.0748 / 0.1887` | 14 / 62 | `0.4769 / 0.4847` | `0.392 m / 0.202 rad` |
  | `dog_colab_servo_100ms_v1` / `dog-v3-servo-100ms` | `servo / 100 ms` | `0.616` | `0.0196 / 0.0716` | 2 / 62 | `0.5939 / 0.6232` | `0.382 m / 0.299 rad` |
  | `dog_colab_servo_200ms_v1` / `dog-v3-servo-200ms` | `servo / 180–220 ms` | `0.540` | `0.0197 / 0.1015` | **7 / 62** | `0.5019 / 0.5433` | `0.471 m / 0.594 rad` |
- **容器内 5 策略 × 5 工况评测（`sim_eval_v4`）现象**：
  - `dog-v3-servo-200ms` 在容器 `servo_200ms` 62 条留出集上达到 61/62（仅 `ai4a_D1_053_KAN01_001_s8` @ f42 失败），关节 RMSE 最低（`0.21378 rad`），但 `xy/yaw` 漂移高达 `0.45388 m / 0.53320 rad`，且在 `timing_100ms / timing_200ms` 去低通工况下剧烈震荡（完成率跌至 `36/62` 与 `39/62`，默认片段 `action_ΔL2` 升至 `1.084 / 0.631`）。
  - 录制 14 条放大近景视频（`1280×720 @ 50 fps`，`distance=0.60 m`）并全部通过 QA，目视确认 `s8_mirror` 上 `dog-v2`（f38）与 `dog-v3-servo-100ms`（f26）仰翻，而 `dog-v3-servo-200ms` 存活但漂移达 `1.445 m`。

### 实验阶段 E2：0.2 s 失败与漂移根因离线诊断（2026-12-29，CPU 离线消融）
- **假设与方法**：利用本机 CPU 脚本 `tools/delay_cpu_probe.py` 对同一 `dog-v3-servo-200ms` checkpoint 执行 45 组 × 62 条离线对照，拆解复位写零、额外子步推进与 World Model 反事实响应。
- **关键发现**（详记录于 [delay_200ms_mitigation.md](htd45h/delay_200ms_mitigation.md)）：
  1. **复位写零与全批时钟污染**：`mjlab` 复位时清空目标后在首次观测前调用 `scene.write_data_to_sim()`，将**绝对 0 rad** 注入延迟队列；且任一并行环境自动复位会无过滤地额外推进整批执行器。CPU 复现“先写绝对零”后，精确重现了官方训练日志中的**全部 7 个失败片名**；仅将队列初始化改为首条有效策略目标回填，同一模型在 180 / 200 / 220 ms 立即降为 **0/62 失败**，但 `xy / yaw` 漂移仍有 `0.464 m / 0.522 rad`。
  2. **World Model 因果错配**：WM 拟合窗口 8 步、想象 32 步，却用带噪原始动作 `raw` 拟合，缺失 FIFO 队列、工作点与一阶滤波内部状态；588 个非首帧反事实窗口中，仅扰动当步左前大腿 `+0.05 rad`（理论上 200 ms 内前 10 步应无差），WM 第 8 步已泄露 `0.00325 rad` 误差。
- **实验设计结论**：新建分支 `dog/fix-delay-clock-wm`（`97535d67`），进行严格双版对照训练：
  - **B0（`DOG_WM_INPUT=raw`）**：仅修复位写零与按单调物理步号推进时钟（验证失败是否消除）。
  - **B1（`DOG_WM_INPUT=servo`）**：在 B0 基础上改用显式舵机执行链输出拟合 WM 并在想象中推进执行链状态（验证漂移与偏航是否显著收敛）。

### 实验阶段 E3：Colab V4 双版对照训练与容器闭环验证（`sim_eval_v5`，2026-12-29）
- **训练配置**：同一 Colab `NVIDIA A100-SXM4-80GB` 运行时（`a100-80g`：`num_envs=12288, wm_batch=8192, policy_batch=12288, tf32`），`DOG_PROFILE=servo`，`DOG_DELAY_MS=180,220`，10,000 iter，seed 0，源码 `97535d67`。
- **导出与校验**：两版均导出为 ONNX（接口不变）并完成 100 帧 PyTorch 数值对齐校验（最大绝对误差 `1.6689e-06` 与 `2.0266e-06`），通过容器 `policy check`、`unittest` 13/13 与 `tests/ros_smoke.py`（`max_diff = 0.00e+00`）。
- **核心消融对照（V3 → B0 → B1）**：
  | 评测维度 / 指标 | V3 (`dog-v3-servo-200ms`) | V4-B0 (`dog-v4-servo-200ms-b0`) | V4-B1 (`dog-v4-servo-200ms-b1`) | B1 相对 V3 变化 |
  | --- | ---: | ---: | ---: | ---: |
  | 训练 `it 10000` `train_ret` | `0.540` | `0.643` | **`0.694`** | `+28.5%` |
  | 训练 `wm nse1 / nse8` | `0.0197 / 0.1015` | `0.0136 / 0.0774` | **`0.0058 / 0.0114`** | **`-70.6% / -88.8%`** |
  | 训练端 62 holdout 失败数 | 7 / 62 | 1 / 62（`s22` @210） | **0 / 62** | **清零** |
  | 训练端 62 holdout `xy / yaw` | `0.471 m / 0.594 rad` | `0.463 m / 0.532 rad` | **`0.298 m / 0.172 rad`** | **`-36.7% / -71.0%`** |
  | 容器 `servo_200ms` 62 留出集完成 | 61 / 62（`s8` @ f42） | **62 / 62** | **62 / 62** | **100% 存活** |
  | 容器 `servo_200ms` 步加权 `xy` | `0.45388 m` | `0.48409 m` | **`0.27950 m`** | **`-38.4%`** |
  | 容器 `servo_200ms` 步加权 `yaw` | `0.53320 rad` | `0.52088 rad` | **`0.14958 rad`** | **`-71.9%`** |
  | 容器 `servo_200ms` 步加权关节 RMSE | `0.21378 rad` | `0.21050 rad` | **`0.18672 rad`** | **`-12.7%`** |
  | 容器默认片段 `s20` `servo_200ms` `yaw` | `0.2425 rad` | `0.1506 rad` | **`0.0357 rad`** | **`-85.3%`** |
  | 容器默认片段 `timing_200ms` `action_ΔL2` | `0.631` | `0.720` | **`0.308`** | **`-51.2%`** |
- **近景视频目检验证（14 条，`12 PASS / 2 WARN`）**：
  - `s8`（`servo_200ms`）：`V3` 于 f42 跌倒终止；`B0` 与 `B1` 均完整存活至 `f 159/159`，末帧 `xy_err` 分别为 `1.744 m` 与 **`0.682 m`（-60.9%）**。
  - `s8_mirror`（`servo_200ms`）：三版均存活至 `f 159/159`，末帧 `xy_err` 为 **`B1 0.481 m`** << `V3 1.445 m` ≈ `B0 1.487 m`。

---

## 4. 关键讨论与已知局限

1. **变量归因清晰**：B0 与 B1 严格同代码、同超参、同 GPU、同种子，仅切换 `DOG_WM_INPUT`（`raw` vs `servo`）。实验清晰分离了两个效应：**时钟与复位修复负责消除提前失稳（失败清零），显式执行链 WM 负责消除相位/增益失配导致的慢性漂移与偏航累积（漂移大降）**。
2. **跨执行器专精化权衡**：B1 高度拟合了 HTD-45H 低通（`K=0.70, T=0.10 s`），在 `servo_100ms`（61/62，`xy 0.283 m / yaw 0.164 rad`）与 `servo_200ms`（62/62）全面领先，但在零延迟无低通 `baseline_0ms` 62 条留出集上完成率降至 `39/62`（低于 V3 `51/62` 与 B0 `56/62`）。
3. **遥控步态保守化**：在 `DrivingEpisode`（静态合成步态参考）+ `servo_200ms` 下，三版均 100% 无跌倒，但 `B1` 在 `0.22 m/s` 档前进仅 `+0.032 m`（V3 `+0.080 m`、`dog-v3-baseline` `+0.251 m`），且 `teleop_mixed_6s` 动作变化率 `action_ΔL2 = 0.382` 略高于 V3（`0.254`）。主要原因是遥控参考步态未针对低通幅值衰减 `K=0.70` 调整，且策略优先保持躯干高度稳定。
4. **批次差异说明**：V3 在 A100-40GB（`8k/4k/8k`）训练，V4-B0/B1 在 A100-80GB（`12k/8k/12k`）训练；B0 与 B1 之间无任何硬件或 batch 混杂因素。

---

## 5. 当前未验证项与下一步实验计划

| 优先级 | 实验/验证项 | 目标与验收标准 |
| --- | --- | --- |
| P0 | 决定是否将 `policies/deploy/active` 切换为 `dog-v4-servo-200ms-b1` | 保持 `dog-v2` 可回退，确认默认运行工况与安全边界 |
| P1 | `dog-v4-servo-200ms-b1` 全量 462 条动作库与异步 `free_run` 回归 | 核验长时异步调度抖动与困难集 `hard` 存活率 |
| P1 | 舵机参数域随机化消融（`K ∈ [0.6, 1.0]`, `T ∈ [0.0, 0.13 s]`, `delay ∈ [100, 220] ms`） | 在保持 `servo_200ms` 0 失败与低漂移的前提下，拉回 `baseline_0ms` / `timing_*` 存活率 |
| P2 | 遥控步态参考适配与低速推进测试 | 解决 `servo_200ms` 下 `0.14 / 0.22 m/s` 遥控原地踏步问题 |
| P2 | HTD-45H 实机联调前准入核验 | 取得舵机通信协议、12 关节标定复核、机械安全限位、反馈定义与实机控制频率后再上机 |

---

## 6. 关联文档与原始数据
- 全 7 版仿真总表：[sim_eval_summary.md](sim_eval_summary.md)
- 既有实验基线与索引：[experiments.md](experiments.md)
- HTD-45H 标定与仿真对齐：[htd45h/README.md](htd45h/README.md) · [htd45h/simulation.md](htd45h/simulation.md)
- 0.2 s 根因分析与 CPU 消融：[htd45h/delay_200ms_mitigation.md](htd45h/delay_200ms_mitigation.md) · [htd45h/delay_cpu_results.csv](htd45h/delay_cpu_results.csv)
- 容器闭环评测原始报告与 JSON：[sim_eval_v4](../out/sim_eval_v4/sim_inference_report.md) · [sim_eval_v5](../out/sim_eval_v5/sim_inference_report.md)
