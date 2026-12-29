# dog-ros v4 闭环仿真推理对照测试报告（重点：dog-v3-servo-200ms）

> 测试日期：2026-12-29  
> 分支 / 基线：`feat/servo-200ms-eval`（基于 `origin/master` `14bcfd8`）  
> 测试对象：`dog-v2`（当前 `active`）、`dog-v3-baseline`、`dog-v3-timing-100ms`、`dog-v3-servo-100ms`、`dog-v3-servo-200ms`（5 策略 × 5 执行工况）  
> 原始定量数据：[benchmark_results.json](benchmark_results.json) · [holdout62_results.json](holdout62_results.json) · 视频目录：[videos/](videos/)

---

## 一、核心结论摘要

1. **全链路校验与回归全部通过**：5 个策略版本均通过容器内显式 `ros2 run dog_policy policy check <name>`；仓库既有 `unittest` **13/13 通过**（`11.885 s`），`tests/ros_smoke.py` 通过（`max_diff = 0.00e+00`）；`policies/deploy/dog-v2` 与 `policies/deploy/active` 保持 `Nov 19 15:32` 未被修改。
2. **`dog-v3-servo-200ms` 在 HTD-45H 舵机工况下存活率顶尖且关节跟踪最优**：
   - 容器内 **62 条留出集（13,056 帧）** `servo_100ms`：**62/62（100.0%，0 失败）**；`servo_200ms`：**61/62（98.4%，仅 1 条失败 `ai4a_D1_053_KAN01_001_s8` @ f42，步数存活率 99.10%）**，且步加权关节 RMSE 全场最低（`0.21378 rad`）。
   - 在 `ai4a_D1_053_KAN01_001_s8_mirror`（`servo_200ms`）对比视频中，`dog-v2`（f38）、`dog-v3-timing-100ms`（f37）、`dog-v3-servo-100ms`（f26）均提前仰翻跌倒，唯独 **`dog-v3-servo-200ms` 完整存活至末帧 f159/159**（但末帧 `xy_err` 累积至 `1.445 m`）。
3. **核心痛点：0.2 s 总滞后 + 舵机低通下的保守化、漂移与跨模型脆弱性**：
   - **`dog-v3-servo-200ms` 漂移偏大、直行偏保守**：`servo_200ms` 62 条留出集上 `xy/yaw` 漂移为 `0.45388 m / 0.53320 rad`，高于 `dog-v3-servo-100ms`（`0.39067 m / 0.31533 rad`，低 14% / 41%）；遥控 `teleop_forward_014`（`servo_200ms`）下 `dog-v3-servo-200ms` 站高误差仅 `0.0018 m` 但前进位移为 `-0.017 m`（几乎原地踏步），`0.22 m/s` 档仅 `+0.080 m`（`servo-100ms` 为 `+0.228 m`、`v3-baseline` 为 `+0.251 m`）。
   - **舵机低通专精过拟合**：去掉 HTD-45H 低通切换至纯延迟 `timing_100ms` / `timing_200ms` 时，两个 `servo` 策略均大幅失稳或震荡——`dog-v3-servo-100ms` 跌至 **24/62 (38.7%) / 29/62 (46.8%)**，`dog-v3-servo-200ms` 跌至 **36/62 (58.1%) / 39/62 (62.9%)**，默认片段 `timing_200ms` 下 `action_ΔL2` 分别飙升至 `0.797 / 0.631`（说明策略已学会用高频/高增益动作对冲舵机低通 `T=0.10 s` 与增益衰减 `K=0.70`）。
   - **训练仓库与 `dog-ros` 留出集失败数差异提示**：`dog_colab_servo_200ms_v1` 在训练仓库 `mjlab`（含训练端随机化/观测噪声/终止判据）评测报 **7/62 失败**，而 `dog-ros` 确定性 MuJoCo 容器内为 **1/62 失败**；两者失败片段存在重叠（`ai4a_D1_053_KAN01_001_s8` 在两端均失败）。
4. **放大近景视频与 `Gemini Helium (Medium)` 验收**：共渲染并编码 **14 条** `1280×720 @ 50 fps` H.264 近景对比视频（`distance=0.60 m, fovy=50°, elevation=-19°`），经两路 `Gemini Helium (Medium)` 子代理逐条验收，**14/14 全部 `PASS`**。

---

## 二、测试环境与资产哈希

### 2.1 运行环境
| 项目 | 详情 |
| --- | --- |
| 容器内 Python / OS | Python `3.10.12` · `Linux-6.6.87.2-microsoft-standard-WSL2-x86_64-with-glibc2.35` |
| ROS / 物理 / 推理 | ROS 2 `humble` · MuJoCo `3.3.7` · ONNX Runtime `1.20.1`（CPU 单线程）· NumPy `1.26.4` |
| 控制与物理周期 | 策略 `20 ms`（50 Hz），物理子步 `5 ms`（200 Hz，每控制步 4 子步）；`100 ms` = 20 子步，`200 ms` = 40 子步 |
| 渲染与视频编码 | 离屏 GLFW 软件渲染 `1280×720 @ 50 fps` → WSL Python 3.12 + `imageio-ffmpeg` H.264 (`yuv420p`, `crf=18`) |

### 2.2 资产路径与 SHA-256
| 资产 | 路径 | SHA-256 | 源码修订 |
| --- | --- | --- | --- |
| `mjcf` | `src/dog_sim/model/dog.xml` | `925ff6cd6e7a75cb45fd369c45f970ef687056976c13fe598303b1a68e4bb1ed` | — |
| `urdf` | `src/dog_controller/model/dog/dog.urdf` | `ef7b0e3c3c6500ffe3bc3707caf3122a9068dd0e879f24dbb0090d4c9f2fbd9f` | — |
| `default_clip` | `motions/dog/ai4a_D1_ex03_KAN02_012_s20.npz` | `001a26d9f1e8a19c536f2893a7867d43f94aeee2e5f32843d4b2d741764ea1b1` | — |
| `htd45h_parameters` | `docs/htd45h/parameters.json` | `4987ceca2dbaa9a4eda5f3eaf3e6e25a9de5c02688aac60820e319a1d48d52bd` | — |
| `dog-v2` (ONNX) | `policies/deploy/dog-v2/policy.onnx` | `911a0ef53585a138ecb63308061f9eb591076310809af21910380ed4d1e2f42e` | `1a19fb45` |
| `dog-v2` (ckpt) | — | `a352db94c20d743731feb872b80f3f106b6ae0db3b74acb02d8310b316e3a087` | `1a19fb45` |
| `dog-v3-baseline` (ONNX) | `policies/deploy/dog-v3-baseline/policy.onnx` | `fb8196c35d7f655fcdae109c000e98b1b86df8138484c5e67bee4b644c360c30` | `8c16a475` |
| `dog-v3-baseline` (ckpt) | — | `c548e18662f5230ae235ce6e9a78d33661c48350a2aec74f93cc5963d52068e9` | `8c16a475` |
| `dog-v3-timing-100ms` (ONNX) | `policies/deploy/dog-v3-timing-100ms/policy.onnx` | `2512f3c215eed00a50096e98ca59b4bd57b0a11885280dba63b354c8b25e496f` | `31491d6e` |
| `dog-v3-timing-100ms` (ckpt) | — | `a27ce4fc87f9b17f1603a07591cb7daf5f12f26886d897d2c64656fefa05f292` | `31491d6e` |
| `dog-v3-servo-100ms` (ONNX) | `policies/deploy/dog-v3-servo-100ms/policy.onnx` | `c2a1ed109442e56bbbf3394fefa02175d20fc47bef8341040dff01e7c5696a9f` | `31491d6e` |
| `dog-v3-servo-100ms` (ckpt) | — | `399146c78a4c56b9bd52b15dbf2f7dd0592d19e8aecc5251bcba7b893815ec7c` | `31491d6e` |
| `dog-v3-servo-200ms` (ONNX) | `policies/deploy/dog-v3-servo-200ms/policy.onnx` | `543a2928ea0cf0a608520f1ff6bc4945f2a2b90d965dda47601a492ffa00269b` | `4f9e1e78` |
| `dog-v3-servo-200ms` (ckpt) | — | `ffea70f839f3298ebd9d141de956bdf9eb651ab796b439d6737ad4172ac96095` | `4f9e1e78` |

> 注：`htd45h_parameters.json` 已包含 `14bcfd8` 提交新增的 ID6 基础等效滞后 `L_s = 0.15 s` 与 `L_eff_s = command_duration_ms / 1000 + L_s` 记录；`training_total_delay_s` 仍保持 `0.1`，不影响既有基线复现。

---

## 三、定量闭环仿真结果（5 策略 × 5 工况）

### 3.1 纯 CPU ONNX 推理耗时（预热 100 次，统计 2000 次）
| 策略版本 | 均值 (ms) | P50 (ms) | P95 (ms) | P99 (ms) | 占 20 ms 周期 (P99) |
| --- | ---: | ---: | ---: | ---: | ---: |
| `dog-v2` | 1.186 | 1.133 | 1.630 | 2.189 | 10.9% |
| `dog-v3-baseline` | 1.252 | 1.192 | 1.752 | 2.387 | 11.9% |
| `dog-v3-timing-100ms` | 1.258 | 1.197 | 1.760 | 2.374 | 11.9% |
| `dog-v3-servo-100ms` | 1.314 | 1.251 | 1.835 | 2.423 | 12.1% |
| `dog-v3-servo-200ms` | 1.246 | 1.191 | 1.696 | 2.212 | 11.1% |

### 3.2 62 条留出集容器内生存率对照（只读挂载 `/reference_motions:ro`，共 13,056 帧）
| 执行工况 | 策略版本 | 延迟子步 | 完成 / 62 | 完成率 | 失败数 | 步数 / 13,056 | 步数存活率 | 步加权 xy (m) | 步加权 yaw (rad) | 步加权关节 RMSE (rad) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `baseline_0ms` | `dog-v2` | 0 | 62 / 62 | 100.0% | 0 | 13,056 | 100.00% | 0.12039 | 0.10948 | 0.09788 |
| `baseline_0ms` | `dog-v3-baseline` | 0 | 62 / 62 | 100.0% | 0 | 13,056 | 100.00% | 0.16208 | 0.12546 | 0.12863 |
| `baseline_0ms` | `dog-v3-timing-100ms` | 0 | 59 / 62 | 95.2% | 3 | 12,847 | 98.40% | 0.31095 | 0.19721 | 0.23064 |
| `baseline_0ms` | `dog-v3-servo-100ms` | 0 | 46 / 62 | 74.2% | 16 | 11,324 | 86.73% | 0.39265 | 0.44725 | 0.26069 |
| `baseline_0ms` | `dog-v3-servo-200ms` | 0 | 51 / 62 | 82.3% | 11 | 11,676 | 89.43% | 0.44316 | 0.50400 | 0.26159 |
| `timing_100ms` | `dog-v2` | 20 | 53 / 62 | 85.5% | 9 | 12,519 | 95.89% | 0.20447 | 0.18923 | 0.18950 |
| `timing_100ms` | `dog-v3-baseline` | 20 | 56 / 62 | 90.3% | 6 | 12,726 | 97.47% | 0.26593 | 0.25060 | 0.20695 |
| `timing_100ms` | `dog-v3-timing-100ms` | 20 | 60 / 62 | 96.8% | 2 | 12,909 | 98.87% | 0.34818 | 0.24687 | 0.20104 |
| `timing_100ms` | `dog-v3-servo-100ms` | 20 | 24 / 62 | 38.7% | 38 | 6,537 | 50.07% | 0.21399 | 0.44808 | 0.30695 |
| `timing_100ms` | `dog-v3-servo-200ms` | 20 | 36 / 62 | 58.1% | 26 | 8,593 | 65.82% | 0.35274 | 0.60943 | 0.28797 |
| `servo_100ms` | `dog-v2` | 20 | 57 / 62 | 91.9% | 5 | 12,498 | 95.73% | 0.43913 | 0.52590 | 0.21473 |
| `servo_100ms` | `dog-v3-baseline` | 20 | 61 / 62 | 98.4% | 1 | 12,938 | 99.10% | 0.45561 | 0.52948 | 0.21932 |
| `servo_100ms` | `dog-v3-timing-100ms` | 20 | 60 / 62 | 96.8% | 2 | 12,872 | 98.59% | 0.46627 | 0.53219 | 0.21794 |
| `servo_100ms` | `dog-v3-servo-100ms` | 20 | 60 / 62 | 96.8% | 2 | 12,859 | 98.49% | 0.37842 | 0.28292 | 0.18639 |
| `servo_100ms` | `dog-v3-servo-200ms` | 20 | 62 / 62 | 100.0% | 0 | 13,056 | 100.00% | 0.46294 | 0.52464 | 0.20951 |
| `timing_200ms` | `dog-v2` | 40 | 42 / 62 | 67.7% | 20 | 10,467 | 80.17% | 0.22267 | 0.23736 | 0.23360 |
| `timing_200ms` | `dog-v3-baseline` | 40 | 54 / 62 | 87.1% | 8 | 11,611 | 88.93% | 0.26047 | 0.33163 | 0.24426 |
| `timing_200ms` | `dog-v3-timing-100ms` | 40 | 59 / 62 | 95.2% | 3 | 12,845 | 98.38% | 0.39639 | 0.30538 | 0.23600 |
| `timing_200ms` | `dog-v3-servo-100ms` | 40 | 29 / 62 | 46.8% | 33 | 7,598 | 58.20% | 0.24906 | 0.36920 | 0.30871 |
| `timing_200ms` | `dog-v3-servo-200ms` | 40 | 39 / 62 | 62.9% | 23 | 10,227 | 78.33% | 0.37763 | 0.58589 | 0.26874 |
| `servo_200ms` | `dog-v2` | 40 | 56 / 62 | 90.3% | 6 | 12,404 | 95.01% | 0.44172 | 0.51437 | 0.23122 |
| `servo_200ms` | `dog-v3-baseline` | 40 | 62 / 62 | 100.0% | 0 | 13,056 | 100.00% | 0.46645 | 0.56222 | 0.23502 |
| `servo_200ms` | `dog-v3-timing-100ms` | 40 | 58 / 62 | 93.5% | 4 | 12,744 | 97.61% | 0.46421 | 0.53474 | 0.23410 |
| `servo_200ms` | `dog-v3-servo-100ms` | 40 | 59 / 62 | 95.2% | 3 | 12,780 | 97.89% | 0.39067 | 0.31533 | 0.21945 |
| `servo_200ms` | `dog-v3-servo-200ms` | 40 | 61 / 62 | 98.4% | 1 | 12,939 | 99.10% | 0.45388 | 0.53320 | 0.21378 |

#### `servo_200ms` 下 62 条留出集失败明细
- **`dog-v2`**（6 条失败）：`ai4a_D1_053_KAN01_001_s8` (34/159), `ai4a_D1_053_KAN01_001_s8_mirror` (38/159), `tencent_dog_star_walk_003_s6` (25/140), `tencent_dog_star_walk_003_s6_mirror` (28/140), `tencent_dog_star_walk_003_s7` (33/128), `tencent_dog_star_walk_003_s7_mirror` (44/128)
- **`dog-v3-baseline`**：0 条失败（62/62 全存活）
- **`dog-v3-timing-100ms`**（4 条失败）：`ai4a_D1_053_KAN01_001_s8_mirror` (37/159), `ai4a_D1_053_KAN01_001_s34` (52/105), `ai4a_D1_ex03_KAN02_012_s41_mirror` (48/108), `tencent_dog_star_walk_003_s7` (51/128)
- **`dog-v3-servo-100ms`**（3 条失败）：`ai4a_D1_053_KAN01_001_s8_mirror` (26/159), `ai4a_D1_053_KAN01_001_s34` (39/105), `ai4a_D1_053_KAN01_001_s34_mirror` (28/105)
- **`dog-v3-servo-200ms`**（1 条失败）：`ai4a_D1_053_KAN01_001_s8` (42/159)

### 3.3 默认参考片段回放（`ai4a_D1_ex03_KAN02_012_s20`，100 帧 / 2.00 s）
| 执行工况 | 策略版本 | 完成 | 平均 xy (m) | 末帧 xy (m) | 平均 yaw (rad) | 关节 RMSE 当帧/下帧 (rad) | 最大高度误差 (m) | 动作平滑 `action_ΔL2` | ω_body RMS (rad/s) |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: | ---: | ---: |
| `baseline_0ms` | `dog-v2` | 100/100 | 0.0157 | 0.0333 | 0.0158 | 0.0523 / 0.0568 | 0.0067 | 0.237 | 0.474 |
| `baseline_0ms` | `dog-v3-baseline` | 100/100 | 0.0179 | 0.0072 | 0.0316 | 0.1751 / 0.1767 | 0.0150 | 0.235 | 0.535 |
| `baseline_0ms` | `dog-v3-timing-100ms` | 100/100 | 0.0385 | 0.0687 | 0.1349 | 0.2314 / 0.2275 | 0.0166 | 0.209 | 0.612 |
| `baseline_0ms` | `dog-v3-servo-100ms` | 100/100 | 0.0292 | 0.0636 | 0.0558 | 0.2137 / 0.2086 | 0.0243 | 0.300 | 0.695 |
| `baseline_0ms` | `dog-v3-servo-200ms` | 100/100 | 0.0453 | 0.0789 | 0.1327 | 0.2073 / 0.2060 | 0.0260 | 0.220 | 0.656 |
| `timing_100ms` | `dog-v2` | 100/100 | 0.0348 | 0.0468 | 0.1862 | 0.1135 / 0.1239 | 0.0110 | 0.256 | 0.438 |
| `timing_100ms` | `dog-v3-baseline` | 100/100 | 0.0286 | 0.0269 | 0.0937 | 0.1996 / 0.2047 | 0.0184 | 0.339 | 0.717 |
| `timing_100ms` | `dog-v3-timing-100ms` | 100/100 | 0.0247 | 0.0384 | 0.2498 | 0.2173 / 0.2185 | 0.0155 | 0.228 | 0.624 |
| `timing_100ms` | `dog-v3-servo-100ms` | 100/100 | 0.0962 | 0.2376 | 0.1333 | 0.2189 / 0.2153 | 0.0247 | 0.981 | 1.281 |
| `timing_100ms` | `dog-v3-servo-200ms` | 100/100 | 0.0698 | 0.2202 | 0.4819 | 0.2394 / 0.2393 | 0.0225 | 1.084 | 1.662 |
| `servo_100ms` | `dog-v2` | 100/100 | 0.0770 | 0.0685 | 0.2634 | 0.1671 / 0.1727 | 0.0106 | 0.236 | 0.282 |
| `servo_100ms` | `dog-v3-baseline` | 100/100 | 0.0752 | 0.0587 | 0.2296 | 0.1968 / 0.2010 | 0.0141 | 0.242 | 0.297 |
| `servo_100ms` | `dog-v3-timing-100ms` | 100/100 | 0.0784 | 0.0657 | 0.4261 | 0.1991 / 0.2024 | 0.0133 | 0.179 | 0.302 |
| `servo_100ms` | `dog-v3-servo-100ms` | 100/100 | 0.0520 | 0.0549 | 0.1659 | 0.1503 / 0.1541 | 0.0159 | 0.323 | 0.392 |
| `servo_100ms` | `dog-v3-servo-200ms` | 100/100 | 0.0759 | 0.0739 | 0.2437 | 0.1795 / 0.1822 | 0.0134 | 0.233 | 0.428 |
| `timing_200ms` | `dog-v2` | 100/100 | 0.0323 | 0.0616 | 0.0876 | 0.1469 / 0.1532 | 0.0141 | 0.271 | 0.484 |
| `timing_200ms` | `dog-v3-baseline` | 100/100 | 0.0566 | 0.0816 | 0.1053 | 0.2174 / 0.2211 | 0.0128 | 0.314 | 0.661 |
| `timing_200ms` | `dog-v3-timing-100ms` | 100/100 | 0.0263 | 0.0451 | 0.3056 | 0.2273 / 0.2295 | 0.0227 | 0.278 | 0.628 |
| `timing_200ms` | `dog-v3-servo-100ms` | 100/100 | 0.1629 | 0.3786 | 0.1024 | 0.2239 / 0.2260 | 0.0289 | 0.797 | 1.187 |
| `timing_200ms` | `dog-v3-servo-200ms` | 100/100 | 0.0335 | 0.0940 | 0.2525 | 0.2046 / 0.2063 | 0.0191 | 0.631 | 0.985 |
| `servo_200ms` | `dog-v2` | 100/100 | 0.0795 | 0.0709 | 0.2773 | 0.1824 / 0.1872 | 0.0130 | 0.236 | 0.267 |
| `servo_200ms` | `dog-v3-baseline` | 100/100 | 0.0745 | 0.0584 | 0.2399 | 0.2047 / 0.2082 | 0.0153 | 0.251 | 0.275 |
| `servo_200ms` | `dog-v3-timing-100ms` | 100/100 | 0.0772 | 0.0620 | 0.4072 | 0.2075 / 0.2105 | 0.0176 | 0.191 | 0.254 |
| `servo_200ms` | `dog-v3-servo-100ms` | 100/100 | 0.0531 | 0.0555 | 0.1884 | 0.1637 / 0.1685 | 0.0185 | 0.328 | 0.391 |
| `servo_200ms` | `dog-v3-servo-200ms` | 100/100 | 0.0766 | 0.0701 | 0.2425 | 0.1833 / 0.1872 | 0.0096 | 0.205 | 0.379 |

### 3.4 可控步态 / 遥控模式对照（`DrivingEpisode`，全部 100 组 100% 完成无跌倒）
#### 直行 +0.14 m/s（7.0 s / 350 步）
| 执行工况 | 策略版本 | 前进 (m) | 横向 (m) | 偏航 (°) | 最低/平均站高 (m) | 最大高度误差 (m) | `action_ΔL2` |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `baseline_0ms` | `dog-v2` | +0.293 | -0.019 | +2.5° | 0.206 / 0.213 | 0.0164 | 0.289 |
| `baseline_0ms` | `dog-v3-baseline` | +0.345 | +0.015 | -1.3° | 0.217 / 0.222 | 0.0063 | 0.195 |
| `baseline_0ms` | `dog-v3-timing-100ms` | +0.270 | +0.047 | +2.0° | 0.215 / 0.220 | 0.0080 | 0.163 |
| `baseline_0ms` | `dog-v3-servo-100ms` | +0.371 | -0.099 | -2.7° | 0.221 / 0.227 | 0.0117 | 0.324 |
| `baseline_0ms` | `dog-v3-servo-200ms` | +0.332 | +0.007 | +3.5° | 0.220 / 0.226 | 0.0077 | 0.322 |
| `servo_100ms` | `dog-v2` | +0.058 | -0.012 | -2.7° | 0.210 / 0.213 | 0.0131 | 0.322 |
| `servo_100ms` | `dog-v3-baseline` | +0.077 | +0.009 | +0.6° | 0.219 / 0.221 | 0.0041 | 0.173 |
| `servo_100ms` | `dog-v3-timing-100ms` | +0.035 | +0.005 | -0.9° | 0.216 / 0.219 | 0.0065 | 0.117 |
| `servo_100ms` | `dog-v3-servo-100ms` | +0.084 | -0.013 | +0.8° | 0.222 / 0.223 | 0.0019 | 0.255 |
| `servo_100ms` | `dog-v3-servo-200ms` | -0.014 | +0.015 | +0.8° | 0.221 / 0.223 | 0.0021 | 0.237 |
| `timing_200ms` | `dog-v2` | +0.390 | -0.065 | -1.5° | 0.204 / 0.213 | 0.0186 | 0.357 |
| `timing_200ms` | `dog-v3-baseline` | +0.375 | +0.020 | -1.6° | 0.217 / 0.223 | 0.0058 | 0.195 |
| `timing_200ms` | `dog-v3-timing-100ms` | +0.353 | +0.034 | +0.7° | 0.215 / 0.220 | 0.0078 | 0.185 |
| `timing_200ms` | `dog-v3-servo-100ms` | +0.468 | -0.136 | -2.0° | 0.222 / 0.226 | 0.0122 | 0.339 |
| `timing_200ms` | `dog-v3-servo-200ms` | +0.350 | -0.007 | -1.8° | 0.220 / 0.226 | 0.0114 | 0.317 |
| `servo_200ms` | `dog-v2` | +0.039 | -0.012 | -1.6° | 0.210 / 0.214 | 0.0132 | 0.336 |
| `servo_200ms` | `dog-v3-baseline` | +0.079 | +0.008 | +0.2° | 0.219 / 0.221 | 0.0040 | 0.185 |
| `servo_200ms` | `dog-v3-timing-100ms` | +0.040 | +0.005 | -1.6° | 0.216 / 0.219 | 0.0066 | 0.125 |
| `servo_200ms` | `dog-v3-servo-100ms` | +0.069 | -0.001 | +0.3° | 0.222 / 0.223 | 0.0019 | 0.251 |
| `servo_200ms` | `dog-v3-servo-200ms` | -0.017 | +0.015 | +0.0° | 0.221 / 0.223 | 0.0018 | 0.225 |

#### 直行 +0.22 m/s（7.0 s / 350 步）
| 执行工况 | 策略版本 | 前进 (m) | 横向 (m) | 偏航 (°) | 最低/平均站高 (m) | 最大高度误差 (m) | `action_ΔL2` |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `baseline_0ms` | `dog-v2` | +0.591 | -0.009 | +1.3° | 0.206 / 0.218 | 0.0164 | 0.306 |
| `baseline_0ms` | `dog-v3-baseline` | +0.643 | +0.040 | -0.2° | 0.218 / 0.223 | 0.0067 | 0.260 |
| `baseline_0ms` | `dog-v3-timing-100ms` | +0.521 | +0.078 | -0.0° | 0.215 / 0.221 | 0.0075 | 0.204 |
| `baseline_0ms` | `dog-v3-servo-100ms` | +0.698 | -0.059 | -1.5° | 0.220 / 0.227 | 0.0141 | 0.417 |
| `baseline_0ms` | `dog-v3-servo-200ms` | +0.671 | -0.006 | +2.3° | 0.220 / 0.226 | 0.0091 | 0.381 |
| `servo_100ms` | `dog-v2` | +0.258 | -0.026 | -2.2° | 0.210 / 0.214 | 0.0125 | 0.373 |
| `servo_100ms` | `dog-v3-baseline` | +0.233 | +0.017 | +1.0° | 0.219 / 0.221 | 0.0037 | 0.231 |
| `servo_100ms` | `dog-v3-timing-100ms` | +0.163 | +0.018 | -0.2° | 0.217 / 0.219 | 0.0061 | 0.151 |
| `servo_100ms` | `dog-v3-servo-100ms` | +0.207 | -0.008 | +1.6° | 0.222 / 0.224 | 0.0019 | 0.345 |
| `servo_100ms` | `dog-v3-servo-200ms` | +0.080 | +0.030 | +0.1° | 0.221 / 0.223 | 0.0018 | 0.289 |
| `timing_200ms` | `dog-v2` | +0.656 | -0.051 | +1.3° | 0.205 / 0.214 | 0.0176 | 0.380 |
| `timing_200ms` | `dog-v3-baseline` | +0.681 | +0.065 | +1.2° | 0.218 / 0.223 | 0.0067 | 0.253 |
| `timing_200ms` | `dog-v3-timing-100ms` | +0.631 | +0.060 | +2.9° | 0.214 / 0.220 | 0.0086 | 0.225 |
| `timing_200ms` | `dog-v3-servo-100ms` | +0.864 | -0.095 | +2.1° | 0.221 / 0.227 | 0.0120 | 0.451 |
| `timing_200ms` | `dog-v3-servo-200ms` | +0.643 | +0.019 | -2.2° | 0.219 / 0.226 | 0.0110 | 0.386 |
| `servo_200ms` | `dog-v2` | +0.244 | -0.027 | -3.2° | 0.211 / 0.215 | 0.0121 | 0.359 |
| `servo_200ms` | `dog-v3-baseline` | +0.251 | +0.026 | +1.2° | 0.219 / 0.221 | 0.0036 | 0.248 |
| `servo_200ms` | `dog-v3-timing-100ms` | +0.163 | +0.010 | -0.7° | 0.217 / 0.219 | 0.0060 | 0.161 |
| `servo_200ms` | `dog-v3-servo-100ms` | +0.228 | +0.002 | +1.6° | 0.222 / 0.224 | 0.0020 | 0.348 |
| `servo_200ms` | `dog-v3-servo-200ms` | +0.080 | +0.021 | -0.7° | 0.221 / 0.223 | 0.0019 | 0.292 |

#### 原地左转 +0.45 rad/s（7.0 s / 350 步）
| 执行工况 | 策略版本 | 前进 (m) | 横向 (m) | 偏航 (°) | 最低/平均站高 (m) | 最大高度误差 (m) | `action_ΔL2` |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `baseline_0ms` | `dog-v2` | -0.089 | -0.058 | +100.6° | 0.206 / 0.212 | 0.0165 | 0.290 |
| `baseline_0ms` | `dog-v3-baseline` | -0.158 | -0.029 | +111.0° | 0.216 / 0.222 | 0.0063 | 0.150 |
| `baseline_0ms` | `dog-v3-timing-100ms` | -0.141 | -0.025 | +95.2° | 0.213 / 0.219 | 0.0098 | 0.134 |
| `baseline_0ms` | `dog-v3-servo-100ms` | +0.011 | -0.028 | +111.2° | 0.220 / 0.227 | 0.0143 | 0.253 |
| `baseline_0ms` | `dog-v3-servo-200ms` | -0.151 | -0.168 | +113.4° | 0.219 / 0.224 | 0.0039 | 0.305 |
| `servo_100ms` | `dog-v2` | -0.094 | +0.048 | +32.0° | 0.210 / 0.213 | 0.0124 | 0.323 |
| `servo_100ms` | `dog-v3-baseline` | -0.094 | +0.050 | +47.3° | 0.218 / 0.221 | 0.0047 | 0.145 |
| `servo_100ms` | `dog-v3-timing-100ms` | -0.074 | +0.048 | +37.5° | 0.217 / 0.219 | 0.0058 | 0.099 |
| `servo_100ms` | `dog-v3-servo-100ms` | -0.076 | +0.035 | +36.4° | 0.222 / 0.223 | 0.0020 | 0.182 |
| `servo_100ms` | `dog-v3-servo-200ms` | -0.094 | +0.030 | +38.6° | 0.220 / 0.222 | 0.0031 | 0.212 |
| `timing_200ms` | `dog-v2` | -0.029 | -0.038 | +86.1° | 0.204 / 0.212 | 0.0191 | 0.339 |
| `timing_200ms` | `dog-v3-baseline` | -0.150 | -0.043 | +110.3° | 0.216 / 0.222 | 0.0071 | 0.150 |
| `timing_200ms` | `dog-v3-timing-100ms` | -0.115 | +0.002 | +95.4° | 0.214 / 0.219 | 0.0083 | 0.150 |
| `timing_200ms` | `dog-v3-servo-100ms` | +0.005 | +0.000 | +117.5° | 0.223 / 0.226 | 0.0118 | 0.237 |
| `timing_200ms` | `dog-v3-servo-200ms` | -0.096 | -0.017 | +83.1° | 0.217 / 0.225 | 0.0116 | 0.316 |
| `servo_200ms` | `dog-v2` | -0.113 | +0.061 | +28.3° | 0.210 / 0.214 | 0.0126 | 0.354 |
| `servo_200ms` | `dog-v3-baseline` | -0.088 | +0.047 | +48.9° | 0.218 / 0.221 | 0.0045 | 0.148 |
| `servo_200ms` | `dog-v3-timing-100ms` | -0.077 | +0.049 | +36.2° | 0.217 / 0.219 | 0.0059 | 0.093 |
| `servo_200ms` | `dog-v3-servo-100ms` | -0.082 | +0.039 | +34.9° | 0.222 / 0.223 | 0.0019 | 0.163 |
| `servo_200ms` | `dog-v3-servo-200ms` | -0.100 | +0.025 | +37.7° | 0.220 / 0.222 | 0.0029 | 0.190 |

#### 复合机动 `STAND→FWD→ARC→STOP`（6.0 s / 300 步）
| 执行工况 | 策略版本 | 前进 (m) | 横向 (m) | 偏航 (°) | 最低/平均站高 (m) | 最大高度误差 (m) | `action_ΔL2` |
| --- | --- | ---: | ---: | ---: | ---: | ---: | ---: |
| `baseline_0ms` | `dog-v2` | +0.276 | +0.052 | +46.8° | 0.208 / 0.216 | 0.0148 | 0.287 |
| `baseline_0ms` | `dog-v3-baseline` | +0.263 | +0.111 | +50.2° | 0.217 / 0.223 | 0.0070 | 0.216 |
| `baseline_0ms` | `dog-v3-timing-100ms` | +0.238 | +0.097 | +44.3° | 0.214 / 0.220 | 0.0090 | 0.176 |
| `baseline_0ms` | `dog-v3-servo-100ms` | +0.373 | +0.013 | +45.1° | 0.221 / 0.227 | 0.0148 | 0.361 |
| `baseline_0ms` | `dog-v3-servo-200ms` | +0.342 | +0.043 | +50.2° | 0.220 / 0.226 | 0.0093 | 0.356 |
| `servo_100ms` | `dog-v2` | +0.046 | -0.004 | +8.8° | 0.210 / 0.214 | 0.0129 | 0.351 |
| `servo_100ms` | `dog-v3-baseline` | +0.074 | +0.040 | +18.3° | 0.219 / 0.221 | 0.0039 | 0.194 |
| `servo_100ms` | `dog-v3-timing-100ms` | +0.043 | +0.022 | +9.8° | 0.216 / 0.219 | 0.0063 | 0.133 |
| `servo_100ms` | `dog-v3-servo-100ms` | +0.076 | +0.009 | +11.8° | 0.222 / 0.224 | 0.0021 | 0.294 |
| `servo_100ms` | `dog-v3-servo-200ms` | +0.008 | +0.031 | +14.1° | 0.221 / 0.223 | 0.0020 | 0.256 |
| `timing_200ms` | `dog-v2` | +0.333 | -0.015 | +37.6° | 0.205 / 0.213 | 0.0175 | 0.374 |
| `timing_200ms` | `dog-v3-baseline` | +0.298 | +0.108 | +52.9° | 0.217 / 0.223 | 0.0059 | 0.214 |
| `timing_200ms` | `dog-v3-timing-100ms` | +0.302 | +0.090 | +43.5° | 0.214 / 0.220 | 0.0090 | 0.196 |
| `timing_200ms` | `dog-v3-servo-100ms` | +0.462 | +0.045 | +48.3° | 0.221 / 0.227 | 0.0128 | 0.376 |
| `timing_200ms` | `dog-v3-servo-200ms` | +0.307 | +0.057 | +39.6° | 0.218 / 0.226 | 0.0120 | 0.374 |
| `servo_200ms` | `dog-v2` | +0.032 | +0.004 | +6.4° | 0.210 / 0.214 | 0.0129 | 0.358 |
| `servo_200ms` | `dog-v3-baseline` | +0.070 | +0.041 | +18.4° | 0.219 / 0.221 | 0.0039 | 0.206 |
| `servo_200ms` | `dog-v3-timing-100ms` | +0.041 | +0.022 | +9.3° | 0.216 / 0.219 | 0.0064 | 0.138 |
| `servo_200ms` | `dog-v3-servo-100ms` | +0.072 | +0.018 | +12.3° | 0.222 / 0.223 | 0.0022 | 0.288 |
| `servo_200ms` | `dog-v3-servo-200ms` | +0.011 | +0.022 | +12.3° | 0.220 / 0.223 | 0.0023 | 0.254 |

---

## 四、放大近景推理视频清单与 `Gemini Helium (Medium)` 验收

统一规格：`1280×720 @ 50 fps`，H.264 (`yuv420p`, `crf=18`)，自由追踪相机 `distance=0.60 m, fovy=50.0°, elevation=-19.0°, azimuth_offset=+132°`。

| # | 文件名 | 大小 | SHA-256（前 16 位） | Helium 验收 | 视觉观察摘要 |
|---:|---|---:|---|:---:|---|
| 1 | [clip_baseline_0ms__dog-v3-servo-200ms.mp4](videos/clip_baseline_0ms__dog-v3-servo-200ms.mp4) | 1,387.0 KiB | `82f98e3423909b5a` | **PASS** | 直立稳定，0 ms 下 `xy_err` 0.011→0.058 m，偏航极小。 |
| 2 | [clip_servo_100ms__dog-v3-servo-200ms.mp4](videos/clip_servo_100ms__dog-v3-servo-200ms.mp4) | 1,102.0 KiB | `f4907b9e902fc629` | **PASS** | 直立稳健，100 ms 下 `xy_err` 0.055→0.107 m。 |
| 3 | [clip_servo_200ms__dog-v2.mp4](videos/clip_servo_200ms__dog-v2.mp4) | 995.3 KiB | `8577beb3dc40a01c` | **PASS** | 初期略低但直立稳定，`xy_err` 0.075→0.095 m。 |
| 4 | [clip_servo_200ms__dog-v3-servo-100ms.mp4](videos/clip_servo_200ms__dog-v3-servo-100ms.mp4) | 1,090.2 KiB | `25f74d2630c34d77` | **PASS** | 默认片段 200 ms 下最准，`1.48s` 处 `xy_err=0.061 m`。 |
| 5 | [clip_servo_200ms__dog-v3-servo-200ms.mp4](videos/clip_servo_200ms__dog-v3-servo-200ms.mp4) | 1,095.5 KiB | `32e9db5c34276c7f` | **PASS** | 200 ms 下姿态平稳无倾覆，`xy_err` 0.045→0.108 m。 |
| 6 | [holdout_ai4a_D1_053_KAN01_001_s8_mirror_servo_200ms__dog-v2.mp4](videos/holdout_ai4a_D1_053_KAN01_001_s8_mirror_servo_200ms__dog-v2.mp4) | 1,239.5 KiB | `a3caddef5611e61d` | **PASS** | 中段失稳偏航，于 `f38` 触发 `orientation` 仰翻终止（脚尖近上缘无裁切）。 |
| 7 | [holdout_ai4a_D1_053_KAN01_001_s8_mirror_servo_200ms__dog-v3-servo-100ms.mp4](videos/holdout_ai4a_D1_053_KAN01_001_s8_mirror_servo_200ms__dog-v3-servo-100ms.mp4) | 1,086.7 KiB | `691896d7c9796f78` | **PASS** | 起步即偏航失稳，于 `f26` 触发 `orientation` 仰翻终止。 |
| 8 | [holdout_ai4a_D1_053_KAN01_001_s8_mirror_servo_200ms__dog-v3-servo-200ms.mp4](videos/holdout_ai4a_D1_053_KAN01_001_s8_mirror_servo_200ms__dog-v3-servo-200ms.mp4) | 2,392.0 KiB | `a000cd902130c7b0` | **PASS** | 全程高挺存活 159/159，但末帧 `xy_err` 累积至 `1.445 m`。 |
| 9 | [holdout_ai4a_D1_053_KAN01_001_s8_servo_200ms__dog-v3-servo-200ms.mp4](videos/holdout_ai4a_D1_053_KAN01_001_s8_servo_200ms__dog-v3-servo-200ms.mp4) | 1,035.6 KiB | `4a4600cc2c8b6e7e` | **PASS** | 唯一失败片段：日志确认 `f42` 触发 `orientation` 仰翻终止（目检采样帧误读为 f72，已按日志校正）。 |
| 10 | [teleop_mixed_baseline_0ms__dog-v3-servo-200ms.mp4](videos/teleop_mixed_baseline_0ms__dog-v3-servo-200ms.mp4) | 3,598.2 KiB | `779406c50b04f7af` | **PASS** | 全程平稳，`h=0.224–0.228 m`，无抖动或失稳。 |
| 11 | [teleop_mixed_servo_100ms__dog-v3-servo-200ms.mp4](videos/teleop_mixed_servo_100ms__dog-v3-servo-200ms.mp4) | 2,582.4 KiB | `183913d8016a8c43` | **PASS** | 姿态接近 0 ms，`h=0.222–0.224 m`，支撑对称。 |
| 12 | [teleop_mixed_servo_200ms__dog-v2.mp4](videos/teleop_mixed_servo_200ms__dog-v2.mp4) | 2,742.8 KiB | `e55e26dc15bc9e6b` | **PASS** | 进入 FWD 后明显下蹲约 1 cm（`0.221→0.212–0.214 m`），未跌倒。 |
| 13 | [teleop_mixed_servo_200ms__dog-v3-servo-100ms.mp4](videos/teleop_mixed_servo_200ms__dog-v3-servo-100ms.mp4) | 2,730.0 KiB | `ee6a93eef9a4b61b` | **PASS** | 高度稳在 `0.223–0.224 m`，无下沉抖动。 |
| 14 | [teleop_mixed_servo_200ms__dog-v3-servo-200ms.mp4](videos/teleop_mixed_servo_200ms__dog-v3-servo-200ms.mp4) | 2,615.0 KiB | `f9913f80d0410b30` | **PASS** | 200 ms 下高度稳在 `0.222–0.223 m`，步幅极小偏保守。 |

> **观测边界**：`read_file` 对 MP4 按约 1 fps 采样关键帧，足以可靠核验构图、裁切、HUD 数值、站姿高度与仰翻/存活状态；帧间高频足滑结合定量指标共同评估。

---

## 五、复现命令与未验证项

### 5.1 复现命令
```bash
# 容器内策略校验与基础回归
DOG_SIM_VIEWER=false ./docker/sim.sh ros2 run dog_policy policy check dog-v3-servo-200ms
DOG_SIM_VIEWER=false ./docker/sim.sh python3 -m unittest discover -s tests -v
DOG_SIM_VIEWER=false ./docker/sim.sh python3 tests/ros_smoke.py

# 5x5 基准评测与 62 条 holdout 只读挂载评测（脚本位于会话 scratch）
docker exec -e DOG_BUILD_ROOT=/opt/dog -e DOG_INSTALL=/opt/dog/install dog-ros-sim-1 bash /workspace/docker/entrypoint.sh python3 /tmp/eval_v4.py
docker compose run --rm -T -e DOG_BUILD_ROOT=/opt/dog -e DOG_INSTALL=/opt/dog/install -v ../supermimic-quadruped/data/npz/dog:/reference_motions:ro -v <scratch>/eval_holdout_62_v4.py:/tmp/eval_holdout_62_v4.py:ro sim bash /workspace/docker/entrypoint.sh python3 /tmp/eval_holdout_62_v4.py
```

### 5.2 未验证项与后续跟进
1. **尚未切换 `active`**：当前 `active` 仍为 `dog-v2`；鉴于 `dog-v3-servo-200ms` 在 `servo_200ms` 下漂移与保守化明显、在 `timing` 工况下脆弱，暂不建议切换 `active`。
2. **全量 462 条动作库与异步 `free_run` 长时抖动未验证**：本轮覆盖默认片段、全部 62 条 `holdout` 留出片段与 4 组遥控工况。
3. **实机 HTD-45H 闭环未验证**：待获取舵机协议、标定复核、机械安全限位与反馈定义后再进入实机验证。
4. **0.2 s 滞后漂移与失败根因及改进方案**：已另派 Codex (`gpt-6.3-astra`, `high`) 独立任务在隔离 worktree 深入分析并输出 `docs/htd45h/delay_200ms_mitigation.md`，待其回传后统一整合。
