# dog-ros 新训练策略仿真推理对照测试报告（v3 评测）

> 测试日期：2026-12-28  
> 测试对象：`dog-v2`（仓库基线 / 当前 `active`）、`dog-v3-baseline`（`dog_colab_v1`，10,000 iter 无延迟基线）、`dog-v3-timing-100ms`（`dog_colab_timing_100ms_v1`，10,000 iter 0.1 s 总延迟训练）  
> 原始定量数据：[benchmark_results.json](benchmark_results.json) · [holdout62_results.json](holdout62_results.json) · 视频目录：[videos/](videos/)

---

## 一、核心结论摘要

1. **导出与容器校验全通过**：两个新训练版本均已导出为 `policy.onnx` + `manifest.json` 并通过 100 帧默认动作 PyTorch vs ONNX Runtime 数值对齐校验（最大绝对误差 `9.54e-7` / `1.67e-6`，均远优于 `atol=1e-5, rtol=1e-4`）。容器内 `ros2 run dog_policy policy check` 全部通过，仓库既有 13/13 单元测试与 `ros_smoke.py`（`max_diff = 0.00e+00`）全部通过；`policies/deploy/dog-v2`、`policies/deploy/active`、`motions/dog` 及 `tests/fixtures` 均未被修改。
2. **0.1 s 延迟（`timing 100 ms`）下的核心收益得到实证**：
   - 在容器内只读挂载的 **62 条留出集（13,056 帧）**对照中，注入 100 ms 总延迟（20 物理子步）后，`dog-v2` 完成率从 **100.0%（62/62）骤降至 85.5%（53/62，9 条跌倒）**，`dog-v3-baseline` 降至 **90.3%（56/62，6 条跌倒）**；而经 100 ms 延迟训练的 **`dog-v3-timing-100ms` 达到最高的 96.8%（60/62，仅 2 条失败，步数存活率 98.87%）**。
   - 在典型失败片段 `ai4a_D1_053_KAN01_001_s8` 的 `timing 100 ms` 对比视频中，`dog-v3-baseline` 于第 81 帧彻底仰翻、`dog-v2` 于第 158 帧侧翻跌倒，唯独 **`dog-v3-timing-100ms` 靠对称撑腿与适度降高缓冲稳定存活至末帧**。
   - 在默认片段（`ai4a_D1_ex03_KAN02_012_s20`）的 `timing 100 ms` 工况下，`dog-v3-timing-100ms` 的平面漂移（`0.0247 m`）和动作平滑度（`action_delta_l2 = 0.228`）均为三者最佳（`dog-v3-baseline` 在 100 ms 延迟下动作变化骤增 +44% 至 `0.339`、躯干角速度 RMS 飙升至 `0.717 rad/s`）。
3. **追踪精度与收敛度权衡**：
   - 在 **0 ms 理想工况（`baseline_0ms`）** 的动作片段回放中，已有 `dog-v2` 的动作追踪精度依然最好（62 条留出集 `joint_rmse = 0.0979 rad`、`xy_drift = 0.1204 m`；默认片段 `joint_rmse = 0.0523 rad`）。`dog-v3-baseline`（10,000 iter）留出集同样 62/62 全存活，但追踪误差略高于 `dog-v2`；`dog-v3-timing-100ms` 在 10,000 iter 下倾向以保守平滑动作优先保存活，位置/偏航跟随精度仍有继续训练或调优空间（62 条留出集 `timing_100ms` 下 `xy_drift = 0.348 m`）。
4. **可控步态 / 遥控模式（`DrivingEpisode`）表现亮眼**：
   - 全部 4 个遥控工况 × 4 种执行配置（48 组测试）三策略 100% 完成无跌倒。
   - 两个 `v3` 新策略在遥控模式下的**机身高度保持与关节跟踪均明显优于 `dog-v2`**：`dog-v3-baseline` 前进位移最大（`0.22 m/s` 档 5 s 前进 `0.643–0.708 m`）、高度误差最小（`≤ 0.0084 m`）、100 ms 延迟下横向偏移仅 `-0.010 m`（`dog-v2` 为 `-0.108 m`）；`dog-v3-timing-100ms` 全工况动作输出最平滑（`action_delta_l2` 约为 `dog-v2` 的一半）且 0 ms 与 100 ms 下姿态高度最一致。
5. **HTD-45H 舵机模型（`servo 100 ms`）暴露物理瓶颈**：
   - 叠加 HTD-45H 量化、4 unit 死区阈值、`K=0.70 / T=0.10 s` 一阶滞后与速率限幅后，**三个策略均出现显著步幅衰减与大漂移**：62 条留出集平面漂移升至 `0.439–0.466 m`、偏航漂移升至 `0.526–0.532 rad`；遥控 `0.14 m/s` 5 s 前进距离由 `~0.30–0.39 m` 衰减至 `0.035–0.077 m`，原地转向由 `~90–111°` 衰减至 `32–47°`。这直接印证了仅靠纯时延（`timing`）训练无法补偿舵机增益衰减与响应滞后，后续需待续训中的 `dog_colab_servo_100ms_v1` 完成后复测。
6. **推理视频拍摄与子代理验收**：
   - 离屏渲染并编码 21 条 1280×720 @ 50 fps H.264 视频（覆盖默认片段 × 3 工况 × 3 版本、遥控复合机动 × 3 工况 × 3 版本、以及留出集 `s8` 100 ms 延迟跌倒对照 × 3 版本）。
   - 经 `Gemini Helium (Medium)` 子代理两轮视觉验收与相机参数调优（从初版 `distance=0.63, fovy=46°` 偏紧构图统一调整为 `distance=0.60, fovy=50°, elevation=-19°` 并全量重拍复查），**最终 21/21 条视频全部 `PASS`**，主体放大清晰、居中跟随、无裁切、无黑屏、HUD 清晰无遮挡。

---

## 二、测试环境与资产校验

### 2.1 运行环境

| 项目 | 详情 |
| --- | --- |
| 宿主机 / 虚拟化 | Windows + WSL2（Linux 6.6.87.2-microsoft-standard-WSL2 x86_64，WSLg X11 `/mnt/wslg/.X11-unix`） |
| 仿真容器 | `dog-ros:sim`（长驻容器 `dog-ros-sim-1`，ROS 2 Humble） |
| 容器内运行库 | Python 3.10.12、MuJoCo 3.3.7、ONNX Runtime 1.20.1（CPUExecutionProvider，单线程）、NumPy 1.26.4 |
| 导出与视频编码环境 | WSL Python 3.12.3 + `../supermimic-quadruped/.venv/lib/python3.12/site-packages`（PyTorch 2.14.1+cu130、ONNX 1.23.2、Pillow 13.0.0、imageio-ffmpeg 0.6.0 / 内置静态 `ffmpeg 7.0.2`，**零新增第三方依赖**） |
| 仿真控制与物理步长 | 策略控制周期 `20 ms`（50 Hz），物理子步 `5 ms`（200 Hz，每控制步 4 子步），`100 ms` 延迟对应 20 物理子步 |

### 2.2 策略与模型资产路径及 SHA-256

| 资产名称 | 路径 | SHA-256 | 备注 / 数值对齐 |
| --- | --- | --- | --- |
| `dog-v2` ONNX（`active`） | `policies/deploy/dog-v2/policy.onnx` | `911a0ef53585a138ecb63308061f9eb591076310809af21910380ed4d1e2f42e` | 既有基线，未修改；`source_revision=1a19fb45` |
| `dog-v2` Checkpoint | `../supermimic-quadruped/logs/dog-v2/ckpt_latest.pt`（清单记录） | `a352db94c20d743731feb872b80f3f106b6ae0db3b74acb02d8310b316e3a087` | — |
| `dog-v3-baseline` ONNX | `policies/deploy/dog-v3-baseline/policy.onnx` | `fb8196c35d7f655fcdae109c000e98b1b86df8138484c5e67bee4b644c360c30` | 100 帧对齐 `max_abs=9.54e-7`, `max_rel=5.59e-5`；`source_revision=8c16a475` |
| `dog-v3-baseline` Checkpoint | `../supermimic-quadruped/logs/dog_colab_v1/ckpt_latest.pt` | `c548e18662f5230ae235ce6e9a78d33661c48350a2aec74f93cc5963d52068e9` | Release `run-dog_colab_v1`，与 `colab_run_meta.json` 一致 |
| `dog-v3-timing-100ms` ONNX | `policies/deploy/dog-v3-timing-100ms/policy.onnx` | `2512f3c215eed00a50096e98ca59b4bd57b0a11885280dba63b354c8b25e496f` | 100 帧对齐 `max_abs=1.67e-6`, `max_rel=6.59e-5`；`source_revision=31491d6e` |
| `dog-v3-timing-100ms` Checkpoint | `../supermimic-quadruped/logs/dog_colab_timing_100ms_v1/ckpt_latest.pt` | `a27ce4fc87f9b17f1603a07591cb7daf5f12f26886d897d2c64656fefa05f292` | Release `run-dog_colab_timing_100ms_v1`，与 `colab_run_meta.json` 一致 |
| MJCF 仿真模型 | `src/dog_sim/model/dog.xml` | `925ff6cd6e7a75cb45fd369c45f970ef687056976c13fe598303b1a68e4bb1ed` | 12 关节位置执行器 `kp=40, kv=1, ±2.2 Nm` |
| URDF 运动学模型 | `src/dog_controller/model/dog/dog.urdf` | `ef7b0e3c3c6500ffe3bc3707caf3122a9068dd0e879f24dbb0090d4c9f2fbd9f` | 关节名/轴/限位与 MJCF 对齐 |
| 默认参考片段 | `motions/dog/ai4a_D1_ex03_KAN02_012_s20.npz` | `001a26d9f1e8a19c536f2893a7867d43f94aeee2e5f32843d4b2d741764ea1b1` | 100 帧（2.00 s），未修改 |
| HTD-45H 舵机参数 | `docs/htd45h/parameters.json` | `8ab7f4c8b189499c7805ab55dcef838dfd4c24be4d46bd5670fbd5909b5e01b3` | `K=0.70, T=0.10 s, 0.2571°/unit, 4 unit, 333.33°/s` |

### 2.3 容器内校验与基础回归记录

- `ros2 run dog_policy policy list`：`dog-v2 (active)`、`dog-v3-baseline`、`dog-v3-timing-100ms`。
- `ros2 run dog_policy policy check dog-v2 / dog-v3-baseline / dog-v3-timing-100ms`：**3/3 通过**（`default clip: ai4a_D1_ex03_KAN02_012_s20`）。
- `python3 -m unittest discover -s tests -v`：**13/13 通过**（耗时 `10.600 s`）。
- `python3 tests/ros_smoke.py`：**通过**（拆分节点 `dog_policy` + `dog_sim` 锁步逐帧一致 `max_diff = 0.00e+00`，`free_run`、播放/暂停/重播与 `/cmd_vel` 遥控链路正常）。
- `git status --short`：仅新增 `policies/deploy/dog-v3-baseline/`、`policies/deploy/dog-v3-timing-100ms/` 及输出目录 `out/sim_eval_v3/`，既有资产零改动。

### 2.4 复现命令汇总

```bash
# 1. 下载两个新训练 checkpoint（Windows / WSL）
gh release download run-dog_colab_v1 -R luo-luo-o/dog-colab-artifacts \
  -p "ckpt_latest.pt" -D "../supermimic-quadruped/logs/dog_colab_v1" --clobber
gh release download run-dog_colab_timing_100ms_v1 -R luo-luo-o/dog-colab-artifacts \
  -p "ckpt_latest.pt" -D "../supermimic-quadruped/logs/dog_colab_timing_100ms_v1" --clobber

# 2. 导出 ONNX 并执行 100 帧数值对齐校验（WSL Python 3.12 + supermimic venv site-packages）
PYTHONPATH=../supermimic-quadruped/.venv/lib/python3.12/site-packages python3 export_v3.py

# 3. 容器内策略检查、单元测试与 ROS 冒烟测试
DOG_SIM_VIEWER=false ./docker/sim.sh bash -c \
  'ros2 run dog_policy policy list && \
   ros2 run dog_policy policy check dog-v2 && \
   ros2 run dog_policy policy check dog-v3-baseline && \
   ros2 run dog_policy policy check dog-v3-timing-100ms && \
   python3 -m unittest discover -s tests -v && \
   python3 tests/ros_smoke.py'

# 4. 容器内定量基准评测（默认片段 + 4 组遥控工况 + 推理计时）
docker exec dog-ros-sim-1 bash -lc \
  'source /opt/ros/humble/setup.bash && source /opt/dog/install/setup.bash && cd /workspace && python3 /tmp/eval_v3.py'

# 5. 容器内只读挂载 62 条留出集生存率对照评测
docker compose run --rm -T -e DOG_BUILD_ROOT=/opt/dog -e DOG_INSTALL=/opt/dog/install \
  -v ../supermimic-quadruped/data/npz/dog:/reference_motions:ro sim \
  bash /workspace/docker/entrypoint.sh python3 /tmp/eval_holdout_62.py
```

---

## 三、定量仿真推理对照结果

### 3.1 纯 CPU ONNX 推理耗时（容器单线程，预热 100 次、统计 2000 次）

| 策略版本 | 均值（ms） | P50（ms） | P95（ms） | P99（ms） | 占 20 ms 周期比例（P99） |
| --- | ---: | ---: | ---: | ---: | ---: |
| `dog-v2` | 0.907 | 0.855 | 1.277 | 1.812 | 9.1% |
| `dog-v3-baseline` | 0.916 | 0.873 | 1.262 | 1.765 | 8.8% |
| `dog-v3-timing-100ms` | 0.975 | 0.918 | 1.330 | 2.091 | 10.5% |

> 三个版本的网络拓扑与输入输出维度完全一致（`obs_history [1, 420]`、`goal [1, 340]` → `action [1, 12]`），P99 均在 `2.1 ms` 以内，具备充足实时余量。

---

### 3.2 默认参考片段回放对照（`ai4a_D1_ex03_KAN02_012_s20`，100 帧 / 2.00 s）

指标口径说明：`joint_rmse（当帧）` 与 `benchmark_workspace.py` 一致（对照 `motion.position[frame]`）；`joint_rmse（下帧）` 与 `tests/htd45h_probe.py` 及 `docs/htd45h/simulation.md` 一致（对照下一参考帧，末帧重复）；`action_ΔL2` 为相邻周期原始策略输出 `a_t - a_{t-1}` 的平均 L2 范数（越小越平滑）；`ω_body RMS` 为躯干机体角速度均方根（反映机身抖动）。

| 执行工况 | 策略版本 | 完成帧数 | 平均平面漂移（m） | 末帧平面漂移（m） | 平均偏航漂移（rad） | 关节 RMSE 当帧/下帧（rad） | 最大高度误差（m） | 最小躯干高度（m） | 动作平滑 `action_ΔL2` | 躯干角速度 RMS（rad/s） |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `baseline`（0 ms） | `dog-v2` | 100/100 | **0.0157** | 0.0333 | **0.0158** | **0.0523** / 0.0568 | **0.0067** | 0.2246 | 0.237 | **0.474** |
| `baseline`（0 ms） | `dog-v3-baseline` | 100/100 | 0.0179 | **0.0072** | 0.0316 | 0.1751 / 0.1767 | 0.0150 | 0.2256 | 0.235 | 0.535 |
| `baseline`（0 ms） | `dog-v3-timing-100ms` | 100/100 | 0.0385 | 0.0687 | 0.1349 | 0.2314 / 0.2275 | 0.0166 | 0.2168 | **0.209** | 0.612 |
| `timing`（100 ms） | `dog-v2` | 100/100 | 0.0348 | 0.0468 | 0.1862 | **0.1135** / 0.1239 | **0.0110** | 0.2222 | 0.256 | **0.438** |
| `timing`（100 ms） | `dog-v3-baseline` | 100/100 | 0.0286 | **0.0269** | **0.0937** | 0.1996 / 0.2047 | 0.0184 | 0.2244 | 0.339 | 0.717 |
| `timing`（100 ms） | `dog-v3-timing-100ms` | 100/100 | **0.0247** | 0.0384 | 0.2498 | 0.2173 / 0.2185 | 0.0155 | 0.2222 | **0.228** | 0.624 |
| `servo`（0 ms，消融） | `dog-v2` | 100/100 | 0.0763 | 0.0718 | 0.2572 | **0.1420** / 0.1480 | **0.0046** | 0.2261 | 0.231 | 0.335 |
| `servo`（0 ms，消融） | `dog-v3-baseline` | 100/100 | 0.0711 | 0.0657 | **0.2098** | 0.1799 / 0.1844 | 0.0121 | 0.2265 | 0.228 | 0.330 |
| `servo`（0 ms，消融） | `dog-v3-timing-100ms` | 100/100 | **0.0604** | **0.0505** | 0.3597 | 0.1928 / 0.1941 | 0.0082 | 0.2265 | **0.187** | **0.308** |
| `servo`（100 ms） | `dog-v2` | 100/100 | 0.0770 | 0.0685 | 0.2634 | **0.1671** / 0.1727 | **0.0106** | 0.2241 | 0.236 | **0.282** |
| `servo`（100 ms） | `dog-v3-baseline` | 100/100 | **0.0752** | **0.0587** | **0.2296** | 0.1968 / 0.2010 | 0.0141 | 0.2258 | 0.242 | 0.297 |
| `servo`（100 ms） | `dog-v3-timing-100ms` | 100/100 | 0.0784 | 0.0657 | 0.4261 | 0.1991 / 0.2024 | 0.0133 | 0.2265 | **0.179** | 0.302 |

> 注：`dog-v2` 在 `baseline 0 ms`（`0.0568 rad`）、`timing 100 ms`（`0.1239 rad`）、`servo 0 ms`（`0.1480 rad`）、`servo 100 ms`（`0.1727 rad`）下的下帧关节 RMSE 与 `docs/htd45h/simulation.md` 历史基准记录 **小数点后 4 位完全复现**。

**关键观察**：
- 从 `baseline 0 ms` 切换至 `timing 100 ms` 时，`dog-v2` 和 `dog-v3-baseline` 的误差全面恶化（`dog-v3-baseline` 出现明显的延迟激发高频抖动，`action_ΔL2` 从 `0.235` 飙升至 `0.339`）；相反，`dog-v3-timing-100ms` 在与其训练条件匹配的 `timing 100 ms` 下，平面漂移反而从 `0.0385 m` 改善至 `0.0247 m`（三者最优），关节 RMSE 也从 `0.2314` 改善至 `0.2173 rad`，且动作平滑度始终保持三者最佳。
- 但 `dog-v3-timing-100ms` 在默认短转向片段上的偏航漂移较大（`0.250 rad` / `0.426 rad`），说明其在 10,000 iter 训练阶段优先学会了“延迟下稳态保平衡”，转向精细跟踪仍偏弱。

---

### 3.3 62 条留出集容器内生存率对照（只读挂载，共 13,056 帧）

因默认片段为留出集中步行回报最高的“稳态基准片段”（三版本全 100/100 通过），本轮额外在仿真容器内只读挂载训练仓库动作库，对全部 62 条 `holdout` 片段运行对照，以量化真实的**存活/跌倒区分度**：

| 执行工况 | 策略版本 | 完成片段数 / 62 | 完成率 | 失败片段数 | 完成步数 / 13,056 | 步数存活率 | 步加权平面漂移（m） | 步加权偏航漂移（rad） | 步加权关节 RMSE（rad） |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `baseline`（0 ms） | `dog-v2` | **62 / 62** | **100.0%** | **0** | **13,056** | **100.00%** | **0.1204** | **0.1095** | **0.0979** |
| `baseline`（0 ms） | `dog-v3-baseline` | **62 / 62** | **100.0%** | **0** | **13,056** | **100.00%** | 0.1621 | 0.1255 | 0.1286 |
| `baseline`（0 ms） | `dog-v3-timing-100ms` | 59 / 62 | 95.2% | 3 | 12,847 | 98.40% | 0.3110 | 0.1972 | 0.2306 |
| `timing`（100 ms） | `dog-v2` | 53 / 62 | 85.5% | 9 | 12,519 | 95.89% | **0.2045** | **0.1892** | **0.1895** |
| `timing`（100 ms） | `dog-v3-baseline` | 56 / 62 | 90.3% | 6 | 12,726 | 97.47% | 0.2659 | 0.2506 | 0.2070 |
| `timing`（100 ms） | `dog-v3-timing-100ms` | **60 / 62** | **96.8%** | **2** | **12,909** | **98.87%** | 0.3482 | 0.2469 | 0.2010 |
| `servo`（100 ms） | `dog-v2` | 57 / 62 | 91.9% | 5 | 12,498 | 95.73% | **0.4391** | **0.5259** | **0.2147** |
| `servo`（100 ms） | `dog-v3-baseline` | **61 / 62** | **98.4%** | **1** | **12,938** | **99.10%** | 0.4556 | 0.5295 | 0.2193 |
| `servo`（100 ms） | `dog-v3-timing-100ms` | 60 / 62 | 96.8% | 2 | 12,872 | 98.59% | 0.4663 | 0.5322 | 0.2179 |

**跌倒/失败明细观察**：
- 在 `timing 100 ms` 下，`dog-v2` 失败 9 条、`dog-v3-baseline` 失败 6 条，而 `dog-v3-timing-100ms` 仅失败 2 条（`ai4a_D1_047z_KAN01_004_s4` 与 `ai4a_D1_047z_KAN01_004_s5_mirror`）。在 `ai4a_D1_053_KAN01_001_s8`、`ai4a_D1_053_KAN01_001_s4_mirror`、`ai4a_D1_ex03_KAN02_012_s24_mirror` 这 3 条动态步行/转向/小跑留出片段上，`dog-v2` 与 `dog-v3-baseline` 均失稳触发保护，唯独 `dog-v3-timing-100ms` 完整存活。
- 值得注意的现象：在 `servo 100 ms` 下三者的完成率反而略高于 `timing 100 ms`（如 `dog-v3-baseline` 达 61/62），但**代价是轨迹严重滞后与缩水**（平面漂移激增至 `~0.45 m`、偏航漂移 `~0.53 rad`），因为 HTD-45H 一阶低通（`T=0.10 s`）和 `K=0.70` 增益衰减把高动态动作“磨平”了，减少了剧烈倾覆但大幅牺牲了运动执行度。

---

### 3.4 可控步态 / 遥控模式对照（`DrivingEpisode`）

复用 `dog_sim.driving.DrivingEpisode` + `dog_policy.runner.PolicyRunner(mode="teleop")`（IK 步态基准 + 航向保持 + 限幅策略修正，参考站高 `gait.height = 0.2228 m`），测试 4 个标准工况：
- `teleop_forward_014`：站立 1 s → `+0.14 m/s` 直行 5 s → 停步 1 s（350 步 / 7.0 s）
- `teleop_forward_022`：站立 1 s → `+0.22 m/s` 高速直行 5 s → 停步 1 s（350 步 / 7.0 s）
- `teleop_turn_left_045`：站立 1 s → `+0.45 rad/s` 原地左转 5 s → 停步 1 s（350 步 / 7.0 s）
- `teleop_mixed_6s`：站立 0.6 s → `+0.16 m/s` 直行 2.4 s → `+0.12 m/s, +0.45 rad/s` 弧线左转 2.0 s → 停步 1.0 s（300 步 / 6.0 s，对应录制视频）

> 全部 4 工况 × 4 执行配置 × 3 策略 = 48 组测试 **100% 完成无跌倒**。下表展示 3 种主工况（`baseline 0 ms`、`timing 100 ms`、`servo 100 ms`）的核心指标（`servo 0 ms` 完整数据见 [benchmark_results.json](benchmark_results.json)）：

#### （1）直行工况：`teleop_forward_014`（+0.14 m/s）与 `teleop_forward_022`（+0.22 m/s）

| 工况 / 执行配置 | 策略版本 | 前进位移（m） | 横向漂移（m） | 偏航变化（°） | 最低/平均站高（m） | 最大高度误差（m） | 关节 RMSE vs Gait（rad） | 动作平滑 `action_ΔL2` |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `0.14 m/s` · `baseline 0ms` | `dog-v2` | 0.293 | -0.019 | +2.53° | 0.206 / 0.213 | 0.0164 | 0.0611 | 0.289 |
| `0.14 m/s` · `baseline 0ms` | `dog-v3-baseline` | **0.345** | **+0.015** | **-1.26°** | **0.217 / 0.222** | **0.0063** | **0.0285** | 0.195 |
| `0.14 m/s` · `baseline 0ms` | `dog-v3-timing-100ms` | 0.270 | +0.047 | +2.03° | 0.215 / 0.220 | 0.0080 | 0.0375 | **0.163** |
| `0.14 m/s` · `timing 100ms` | `dog-v2` | 0.327 | -0.108 | -3.21° | 0.206 / 0.212 | 0.0171 | 0.1285 | 0.377 |
| `0.14 m/s` · `timing 100ms` | `dog-v3-baseline` | **0.393** | **-0.010** | **-0.63°** | **0.218 / 0.223** | **0.0069** | 0.1100 | 0.201 |
| `0.14 m/s` · `timing 100ms` | `dog-v3-timing-100ms` | 0.308 | +0.033 | -2.67° | 0.214 / 0.220 | 0.0088 | **0.1084** | **0.183** |
| `0.14 m/s` · `servo 100ms` | `dog-v2` | 0.058 | -0.012 | -2.65° | 0.210 / 0.213 | 0.0131 | 0.1112 | 0.322 |
| `0.14 m/s` · `servo 100ms` | `dog-v3-baseline` | **0.077** | +0.009 | **+0.63°** | **0.219 / 0.221** | **0.0041** | 0.1010 | 0.173 |
| `0.14 m/s` · `servo 100ms` | `dog-v3-timing-100ms` | 0.035 | **+0.005** | -0.94° | 0.216 / 0.219 | 0.0065 | **0.1000** | **0.117** |
| `0.22 m/s` · `baseline 0ms` | `dog-v2` | 0.591 | **-0.009** | +1.30° | 0.206 / 0.218 | 0.0164 | 0.0465 | 0.306 |
| `0.22 m/s` · `baseline 0ms` | `dog-v3-baseline` | **0.643** | +0.040 | -0.23° | **0.218 / 0.223** | **0.0067** | **0.0324** | 0.260 |
| `0.22 m/s` · `baseline 0ms` | `dog-v3-timing-100ms` | 0.521 | +0.078 | **-0.03°** | 0.215 / 0.221 | 0.0075 | 0.0415 | **0.204** |
| `0.22 m/s` · `timing 100ms` | `dog-v2` | 0.635 | -0.050 | -0.57° | 0.206 / 0.214 | 0.0171 | 0.1509 | 0.384 |
| `0.22 m/s` · `timing 100ms` | `dog-v3-baseline` | **0.708** | **-0.004** | **+0.53°** | **0.217 / 0.223** | 0.0084 | 0.1394 | 0.254 |
| `0.22 m/s` · `timing 100ms` | `dog-v3-timing-100ms` | 0.561 | +0.031 | -2.38° | 0.215 / 0.221 | **0.0081** | **0.1352** | **0.222** |
| `0.22 m/s` · `servo 100ms` | `dog-v2` | **0.258** | -0.026 | -2.16° | 0.210 / 0.214 | 0.0125 | 0.1397 | 0.373 |
| `0.22 m/s` · `servo 100ms` | `dog-v3-baseline` | 0.233 | **+0.017** | +0.97° | **0.219 / 0.221** | **0.0037** | 0.1315 | 0.231 |
| `0.22 m/s` · `servo 100ms` | `dog-v3-timing-100ms` | 0.163 | +0.018 | **-0.23°** | 0.217 / 0.219 | 0.0061 | **0.1297** | **0.151** |

#### （2）转向与复合机动：`teleop_turn_left_045`（+0.45 rad/s）与 `teleop_mixed_6s`

| 工况 / 执行配置 | 策略版本 | 前进位移（m） | 横向漂移（m） | 偏航变化（°） | 最低/平均站高（m） | 最大高度误差（m） | 关节 RMSE vs Gait（rad） | 动作平滑 `action_ΔL2` |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `turn +0.45` · `baseline 0ms` | `dog-v2` | -0.089 | -0.058 | +100.6° | 0.206 / 0.212 | 0.0165 | 0.0645 | 0.290 |
| `turn +0.45` · `baseline 0ms` | `dog-v3-baseline` | -0.158 | -0.029 | **+111.0°** | **0.216 / 0.222** | **0.0063** | **0.0287** | 0.150 |
| `turn +0.45` · `baseline 0ms` | `dog-v3-timing-100ms` | -0.141 | **-0.025** | +95.2° | 0.213 / 0.219 | 0.0098 | 0.0388 | **0.134** |
| `turn +0.45` · `timing 100ms` | `dog-v2` | -0.039 | -0.048 | +92.6° | 0.205 / 0.212 | 0.0177 | 0.1131 | 0.340 |
| `turn +0.45` · `timing 100ms` | `dog-v3-baseline` | -0.159 | **-0.004** | **+104.3°** | **0.216 / 0.222** | **0.0067** | 0.0943 | 0.179 |
| `turn +0.45` · `timing 100ms` | `dog-v3-timing-100ms` | -0.125 | -0.041 | +88.2° | 0.214 / 0.219 | 0.0086 | **0.0934** | **0.163** |
| `turn +0.45` · `servo 100ms` | `dog-v2` | -0.094 | +0.048 | +32.0° | 0.210 / 0.213 | 0.0124 | 0.0924 | 0.323 |
| `turn +0.45` · `servo 100ms` | `dog-v3-baseline` | -0.094 | +0.050 | **+47.3°** | **0.218 / 0.221** | **0.0047** | 0.0823 | 0.145 |
| `turn +0.45` · `servo 100ms` | `dog-v3-timing-100ms` | -0.074 | +0.048 | +37.5° | 0.217 / 0.219 | 0.0058 | **0.0817** | **0.099** |
| `mixed 6s` · `baseline 0ms` | `dog-v2` | 0.276 | +0.052 | +46.8° | 0.208 / 0.216 | 0.0148 | 0.0496 | 0.287 |
| `mixed 6s` · `baseline 0ms` | `dog-v3-baseline` | 0.263 | +0.111 | **+50.2°** | **0.217 / 0.223** | **0.0070** | **0.0297** | 0.216 |
| `mixed 6s` · `baseline 0ms` | `dog-v3-timing-100ms` | 0.238 | +0.097 | +44.3° | 0.214 / 0.220 | 0.0090 | 0.0389 | **0.176** |
| `mixed 6s` · `timing 100ms` | `dog-v2` | 0.299 | -0.029 | +36.6° | 0.206 / 0.213 | 0.0166 | 0.1310 | 0.394 |
| `mixed 6s` · `timing 100ms` | `dog-v3-baseline` | **0.304** | +0.106 | **+50.5°** | **0.217 / 0.223** | **0.0080** | 0.1159 | 0.225 |
| `mixed 6s` · `timing 100ms` | `dog-v3-timing-100ms` | 0.261 | +0.084 | +39.0° | 0.214 / 0.220 | 0.0088 | **0.1138** | **0.198** |
| `mixed 6s` · `servo 100ms` | `dog-v2` | 0.046 | -0.004 | +8.8° | 0.210 / 0.214 | 0.0129 | 0.1158 | 0.351 |
| `mixed 6s` · `servo 100ms` | `dog-v3-baseline` | **0.074** | +0.040 | **+18.3°** | **0.219 / 0.221** | **0.0039** | 0.1066 | 0.194 |
| `mixed 6s` · `servo 100ms` | `dog-v3-timing-100ms` | 0.043 | +0.022 | +9.8° | 0.216 / 0.219 | 0.0063 | **0.1054** | **0.133** |

---

## 四、推理视频拍摄方案与 `Gemini Helium (Medium)` 视觉验收结论

### 4.1 相机拉近放大与构图迭代过程

- **与默认视角对比**：`src/dog_sim/dog_sim/visualization.py` 默认使用 `mjCAMERA_TRACKING`（跟踪 `trunk` 原点、`distance=0.92 m`、`elevation=-26°`），主体偏小且上方天空留白过多。本轮改为自由追踪相机（每帧锁定 `trunk` 的 X/Y 与 `trunk`—最低足端垂直中点 `z_center = clip(0.5*(z_trunk + min_z_foot) + 0.015, 0.10, 0.22)`），在 `1280×720 @ 50 fps` 下显著拉近放大并叠加左上角半透明英文 HUD（版本名、工况、时间/帧号、实时高度、`xy_err` 与存活/跌倒状态）。
- **两轮拍摄与 `Gemini Helium (Medium)` 复查闭环**：
  1. **首轮拍摄**：默认片段 9 条与遥控复合机动 9 条采用 `distance=0.63 m, fovy=46°, elevation=-19.5°`，留出集 `s8` 对照 3 条采用 `distance=0.60 m, fovy=50°, elevation=-19.0°`。三路 `Gemini Helium (Medium)` 子代理检查后均给出 `PASS`，但一致指出 `fovy=46°` 组下缘右下足垫与左上 HUD 留白偏紧（尤其 `teleop_mixed_servo_100ms__dog-v3-timing-100ms` 在 `ARC` 阶段呈临界紧边），而 `distance=0.60 m, fovy=50°` 组留白均衡舒适，即便仰面翻车也不裁切。
  2. **参数调优与全量重拍复查**：主会话据此将 18 条默认片段与遥控视频**全部统一重拍为 `distance=0.60 m, fovy=50.0°, elevation=-19.0°, azimuth_offset=+132°`**（遥控模式带航向低通跟随 `alpha=0.06`），再次交由 `Gemini Helium (Medium)` 子代理逐条像素级复查。最终 **21/21 条全部 `PASS`**，主体约占画面高度 65%–70%、清晰居中、四足底边及 HUD 留白充裕、无裁切无黑屏。

### 4.2 视觉表现汇总（基于 `Gemini Helium (Medium)` 逐条目检）

> **观测边界说明**：`read_file` 对 MP4 视频按约 1 fps 返回关键帧序列（2 s 片段返回 2 帧、3 s 留出集返回 3–4 帧、6 s 遥控返回 6 帧），足以可靠核验构图裁切、HUD 读数、站姿高度、机身倾角/偏航与跌倒翻车过程；帧间高频微小足滑与瞬时抬腿峰值结合第三章定量指标共同分析。

1. **A 组：默认参考片段（`ai4a_D1_ex03_KAN02_012_s20`，9 条）**
   - **`baseline (0 ms)`**：三版站姿端正稳固（`h = 0.233–0.241 m`），外观轮廓接近；`dog-v2`（`0.014 m`）与 `dog-v3-baseline`（`0.012 m`）在 `t=1.48 s` 的位置追踪略优于 `dog-v3-timing-100ms`（`0.044 m`）。
   - **`timing (100 ms)`**：三版均稳态存活（`STATUS: OK`）；`t=0.48 s` 时 `dog-v3-timing-100ms` 站姿略压低缓冲（`0.226 m`）但取得三者最低初始 `xy_err`（`0.037 m`），至 `t=1.48 s` 高度回升至 `0.242 m` 且误差收敛至 `0.025 m`。
   - **`servo (100 ms)`**：三版无塌身或跌倒（`h = 0.231–0.239 m`），但受舵机增益衰减与滞后主导，三者 `xy_err` 同步扩大至 `0.093–0.096 m` 且肉眼姿态趋同。
2. **B 组：留出集步行片段 `ai4a_D1_053_KAN01_001_s8`（`timing 100 ms` 跌倒 vs 存活对照，3 条）**
   - **`dog-v2`**：中段明显向左偏航、双前腿不对称前撑失衡，至第 **158 帧**触发 `orientation` 保护并**侧翻倒地**露出底盘腹板（末帧 `h=0.145 m`）。
   - **`dog-v3-baseline`**：起步即出现大偏航（`t=0.48 s` 时 `xy_err=0.128 m`），第 **81 帧**即触发 `orientation` 保护并在中后段**彻底仰面翻车（四脚朝天，`h=0.042 m`）**，崩解最快最剧烈。
   - **`dog-v3-timing-100ms`**：虽同样出现偏航与累计位置偏移（末帧 `xy_err=0.730 m`），但全程依靠**双前腿对称前伸与中段适度降高缓冲（`h=0.216 m`）**稳住底盘水平，**完整存活至末帧 `f159/159` 并恢复自然站姿（`h=0.230 m`）**。
3. **C 组：可控步态 / 遥控复合机动 `Teleop Mixed`（9 条）**
   - **`baseline (0 ms)`**：三版均流畅完成 `STAND → FWD → ARC → STOP`，无跌倒；肉眼可见两个 `v3` 版本比 `dog-v2` 站姿更挺拔（`h ≈ 0.220–0.228 m` vs `v2` 的 `0.210–0.220 m`）。
   - **`timing (100 ms)`**：差异清晰显现——**`dog-v2` 出现肉眼可见的持续下沉塌身**（前进与停步仅 `0.208–0.211 m`，停步未回弹）；**`dog-v3-baseline` 保持高重心但左转段短暂上抬至 `0.226 m`**；**`dog-v3-timing-100ms` 在 `0 ms` 与 `100 ms` 下高度曲线与步态节奏一致性最佳**（仅 `±2–5 mm` 微幅波动）。
   - **`servo (100 ms)`**：三版均表现为明显小幅保守迈步（印证定量位移衰减），其中 `dog-v2` 下沉最明显（`0.221 → 0.210 → 0.213 m`，停步未回弹），而 `dog-v3-baseline`（`0.222 → 0.219 → 0.222 m`）与 `dog-v3-timing-100ms`（`0.221 → 0.217 → 0.221 m`）均挺拔平稳且停步完全恢复初始高度。

### 4.3 已验收视频文件清单（共 21 条，目录：`E:\codes-GitHub\dog-ros\out\sim_eval_v3\videos\`）

统一规格：`1280×720`，`50 fps`，H.264 (`yuv420p`, `crf=18`)，相机参数 `distance=0.60 m, fovy=50°, elevation=-19°`。

| # | 文件名 | 任务 / 工况 | 策略版本 | 渲染帧数 | 大小 | SHA-256（前 16 位） | Helium 验收 |
|---:|---|---|---|---:|---:|---|:---:|
| 1 | [clip_baseline_0ms__dog-v2.mp4](videos/clip_baseline_0ms__dog-v2.mp4) | 默认片段 · `baseline 0 ms` | `dog-v2` | 116 | 1,317.4 KiB | `523b34b7fcdc5522` | **PASS** |
| 2 | [clip_baseline_0ms__dog-v3-baseline.mp4](videos/clip_baseline_0ms__dog-v3-baseline.mp4) | 默认片段 · `baseline 0 ms` | `dog-v3-baseline` | 116 | 1,251.1 KiB | `a4fb48ed4059a48a` | **PASS** |
| 3 | [clip_baseline_0ms__dog-v3-timing-100ms.mp4](videos/clip_baseline_0ms__dog-v3-timing-100ms.mp4) | 默认片段 · `baseline 0 ms` | `dog-v3-timing-100ms` | 116 | 1,280.7 KiB | `77bcea8c9d6f5e82` | **PASS** |
| 4 | [clip_timing_100ms__dog-v2.mp4](videos/clip_timing_100ms__dog-v2.mp4) | 默认片段 · `timing 100 ms` | `dog-v2` | 116 | 1,193.7 KiB | `1079be7ceddca597` | **PASS** |
| 5 | [clip_timing_100ms__dog-v3-baseline.mp4](videos/clip_timing_100ms__dog-v3-baseline.mp4) | 默认片段 · `timing 100 ms` | `dog-v3-baseline` | 116 | 1,400.0 KiB | `b55bf29aaf4a052d` | **PASS** |
| 6 | [clip_timing_100ms__dog-v3-timing-100ms.mp4](videos/clip_timing_100ms__dog-v3-timing-100ms.mp4) | 默认片段 · `timing 100 ms` | `dog-v3-timing-100ms` | 116 | 1,225.5 KiB | `483adb2091a75547` | **PASS** |
| 7 | [clip_servo_100ms__dog-v2.mp4](videos/clip_servo_100ms__dog-v2.mp4) | 默认片段 · `servo 100 ms` | `dog-v2` | 116 | 1,013.9 KiB | `9f4c7064f18f420e` | **PASS** |
| 8 | [clip_servo_100ms__dog-v3-baseline.mp4](videos/clip_servo_100ms__dog-v3-baseline.mp4) | 默认片段 · `servo 100 ms` | `dog-v3-baseline` | 116 | 1,006.8 KiB | `1a52309405d140ca` | **PASS** |
| 9 | [clip_servo_100ms__dog-v3-timing-100ms.mp4](videos/clip_servo_100ms__dog-v3-timing-100ms.mp4) | 默认片段 · `servo 100 ms` | `dog-v3-timing-100ms` | 116 | 947.7 KiB | `efc0a88ad5a715f0` | **PASS** |
| 10 | [holdout_s8_timing_100ms__dog-v2.mp4](videos/holdout_s8_timing_100ms__dog-v2.mp4) | 留出集 `s8` · `timing 100 ms`（`f158` 侧翻） | `dog-v2` | 175 | 3,150.9 KiB | `e98efee829730cf6` | **PASS** |
| 11 | [holdout_s8_timing_100ms__dog-v3-baseline.mp4](videos/holdout_s8_timing_100ms__dog-v3-baseline.mp4) | 留出集 `s8` · `timing 100 ms`（`f81` 仰翻） | `dog-v3-baseline` | 132 | 2,991.0 KiB | `6a4372f89bdd3cff` | **PASS** |
| 12 | [holdout_s8_timing_100ms__dog-v3-timing-100ms.mp4](videos/holdout_s8_timing_100ms__dog-v3-timing-100ms.mp4) | 留出集 `s8` · `timing 100 ms`（存活） | `dog-v3-timing-100ms` | 175 | 3,340.9 KiB | `7095c493f993222b` | **PASS** |
| 13 | [teleop_mixed_baseline_0ms__dog-v2.mp4](videos/teleop_mixed_baseline_0ms__dog-v2.mp4) | 遥控复合机动 · `baseline 0 ms` | `dog-v2` | 316 | 3,497.3 KiB | `e95f0ba525739d86` | **PASS** |
| 14 | [teleop_mixed_baseline_0ms__dog-v3-baseline.mp4](videos/teleop_mixed_baseline_0ms__dog-v3-baseline.mp4) | 遥控复合机动 · `baseline 0 ms` | `dog-v3-baseline` | 316 | 3,557.0 KiB | `b869cf17d5e80482` | **PASS** |
| 15 | [teleop_mixed_baseline_0ms__dog-v3-timing-100ms.mp4](videos/teleop_mixed_baseline_0ms__dog-v3-timing-100ms.mp4) | 遥控复合机动 · `baseline 0 ms` | `dog-v3-timing-100ms` | 316 | 3,401.2 KiB | `14ef963c7d51177f` | **PASS** |
| 16 | [teleop_mixed_timing_100ms__dog-v2.mp4](videos/teleop_mixed_timing_100ms__dog-v2.mp4) | 遥控复合机动 · `timing 100 ms` | `dog-v2` | 316 | 3,494.4 KiB | `3cc43dc2c0673b30` | **PASS** |
| 17 | [teleop_mixed_timing_100ms__dog-v3-baseline.mp4](videos/teleop_mixed_timing_100ms__dog-v3-baseline.mp4) | 遥控复合机动 · `timing 100 ms` | `dog-v3-baseline` | 316 | 3,674.1 KiB | `9a654b68fa280e96` | **PASS** |
| 18 | [teleop_mixed_timing_100ms__dog-v3-timing-100ms.mp4](videos/teleop_mixed_timing_100ms__dog-v3-timing-100ms.mp4) | 遥控复合机动 · `timing 100 ms` | `dog-v3-timing-100ms` | 316 | 3,556.0 KiB | `34de1f5da2a354dc` | **PASS** |
| 19 | [teleop_mixed_servo_100ms__dog-v2.mp4](videos/teleop_mixed_servo_100ms__dog-v2.mp4) | 遥控复合机动 · `servo 100 ms` | `dog-v2` | 316 | 2,758.4 KiB | `7d43b6e19338c3b3` | **PASS** |
| 20 | [teleop_mixed_servo_100ms__dog-v3-baseline.mp4](videos/teleop_mixed_servo_100ms__dog-v3-baseline.mp4) | 遥控复合机动 · `servo 100 ms` | `dog-v3-baseline` | 316 | 2,683.3 KiB | `53e096217d24fbe4` | **PASS** |
| 21 | [teleop_mixed_servo_100ms__dog-v3-timing-100ms.mp4](videos/teleop_mixed_servo_100ms__dog-v3-timing-100ms.mp4) | 遥控复合机动 · `servo 100 ms` | `dog-v3-timing-100ms` | 316 | 2,674.2 KiB | `c1c4485cf77a24ad` | **PASS** |

---

## 五、未验证项与后续建议

1. **`dog_colab_servo_100ms_v1` 尚未纳入本轮评测**：该版本（含 0.1 s 总延迟 + HTD-45H 舵机模型训练）仍在原 Colab 训练会话定时续训中，本轮严格未触碰其浏览器或定时任务。鉴于本轮 `servo 100 ms` 工况下三个已有版本均出现明显步幅衰减与漂移放大，待其完成训练后建议直接复用本套评测与视频管线补测 `dog-v3-servo-100ms`。
2. **全量 462 条动作库回归未执行**：本轮覆盖了默认部署片段、全部 62 条 `holdout` 留出片段及 4 组遥控工况；`train`（314 条）与 `hard`（86 条）全库回归尚未在本容器内跑完。
3. **ROS 2 异步 `free_run` 长期抖动与实物闭环未验证**：本轮仅用 `ros_smoke.py` 验证了 `dog-v2` 的 `lockstep` / `free_run` / `/cmd_vel` 链路；新版本在 `free_run` 调度抖动下的长时对比、以及实机 HTD-45H 舵机协议、标定复核、机械安全限位、上行反馈延迟与回差仍待实物接入后闭环验证。
4. **策略部署建议**：
   - 若仅用于 0 ms 理想仿真展示或默认动作回放，`dog-v2` 仍是当前 `active` 最佳基线，暂不建议切换 `active`；
   - 若面向含约 0.1 s 端到端控制延迟的部署验证，`dog-v3-timing-100ms` 在留出集存活率（96.8% vs 85.5%）与动作平滑度上优势明确，但建议结合更长迭代或待 `dog_colab_servo_100ms_v1` 产出后统一决策下一代 `active` 版本。
