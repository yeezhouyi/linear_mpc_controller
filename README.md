# linear_mpc_controller

![ci](https://github.com/yeezhouyi/linear_mpc_controller/actions/workflows/ci.yml/badge.svg?branch=main)

面向差速移动机器人的 **C++17 持久化 OSQP 线性时变 MPC 局部规控器**（ROS 2 / Nav2 控制器插件 + Python 参考核心双实现）。项目覆盖从运动学建模、投影接受门/重捕获、延迟补偿、角速度扰动观测器（Yaw DOB）、两段式末端停靠（Terminal Docking）到 **`local_costmap` 实时 $L_1+L_2$ 软走廊动态绕障**的完整链路，并已在真实差速小车（LEAP_ROS：ESP32-S3 + 霍尔编码器 + 6-DoF IMU + 360° 2D LiDAR，ROS 2 Humble + EKF + `slam_toolbox` + Nav2）上完成 **Group 1–5 闭环实车验收与 Phase B `n = 11` 重复性统计验证**，全部实车指标由 2D LiDAR Point-to-Line ICP 真值（0 拒识帧）与物理尺测量交叉核验。

- **实时求解性能**：OSQP 求解器持久化热更新（固定 CSC 稀疏模板，首拍 1 次 `osqp_setup()`，后续零 workspace 重分配）+ 零堆分配走廊提取器，在 WSL2 与 4 核 Humble VM 上实测稳态求解中位数 **`p50 = 249–359 us`**（20 Hz / 50 ms 控制周期内占比 `< 1%`）。
- **端到端验证体系**：`21/21` CTest 跨语言/行为回归测试 + `4/4` Python 评估单测 + `v2_ablation_sim` 物理闭环门禁 + 实车 Group 1–5 & Phase B `n = 11` 真值实验（完整报告见 [`eval/realcar_v2/REALCAR_V2_REPORT.md`](eval/realcar_v2/REALCAR_V2_REPORT.md) 与 [`docs/phase_b_engineering_roadmap.md`](docs/phase_b_engineering_roadmap.md)）。

---

## 实车动态走廊绕障（Group 5 `n = 11` 统计验收与真值轨迹）

全局参考刻意下发**直接穿过实体障碍箱的直线路径**（`--allow-on-path-obstacle`），完全排除全局重规划介入，100% 由局部 `LinearMpcNav2Controller` 动态走廊软约束 QP 自主完成侧向绕障、贴边避让与回轨停靠（2D LiDAR ICP `ref_pose` 无累积漂移真值）：

<!-- TODO(media): 补录实车绕障 + RViz /corridor_markers 画中画视频后，在此插入 GIF 预览 -->

| Phase B Run 07：左绕工况（最小净距 **`162.21 mm`**，全程零折返） | Phase B Run 08：正中线对称盒同伦硬锁右绕（净距 **`129.10 mm`**，ICP 航向误差 **`0.060°`**） |
|---|---|
| ![Phase B Run 07 Left Bypass](eval/realcar_v2/plots/fig5c_phase_b_g5_left.png) | ![Phase B Run 08 Centered Box Homotopy Lock](eval/realcar_v2/plots/fig5d_phase_b_g5_centered_lock.png) |

### Group 5 实车重复性统计汇总（`n = 11` 独立闭环测试）

在 `L = 1.20 m` 穿箱直道（左绕 3 趟 + 右绕 8 趟，全程无全局重规划）下连续执行 11 趟实车验收（原始汇总见 [`eval/realcar_v2/data/phase_b_g5_summary.json`](eval/realcar_v2/data/phase_b_g5_summary.json)）：

| 统计指标 | 验收目标 | `n = 11` 实测均值 ± 标准差 | 最差样本（Worst-Case） |
|---|---|---:|---|
| **任务完成率（`SUCCEEDED`）** | `10 / 10 (100%)` | **`11 / 11 (100.0%)`** | — |
| **零碰撞率（`min_clearance > 0`）** | `10 / 10 (100%)` | **`11 / 11 (100.0%)`** | — |
| **最小车体净距（mm）** | `>= 40.0 mm` | **`110.37 ± 40.43 mm`** | `19.01 mm`（`run03`，裕度调优前；`run04–11` 稳定在 `95.71–165.63 mm`） |
| **最大侧向绕行偏移（mm）** | `260–330 mm` | **`314.44 ± 63.68 mm`** | `431.34 mm`（`run10`） |
| **ICP 终点位置误差（mm）** | `<= 55.0 mm` | **`30.86 ± 13.87 mm`** | `53.55 mm`（`run04`） |
| **ICP 终点航向误差（deg）** | `<= 2.5°` | **`1.284 ± 0.934°`** | `3.684°`（`run06`，最优 `0.060°` @ `run08`） |
| **单趟总耗时（s）** | `14.0–16.5 s` | **`15.88 ± 1.90 s`** | `21.20 s`（`run02`） |

---

## 实车全场景闭环验证汇总（Group 1–5 + Phase B 长走廊扩展）

*硬件平台：LEAP_ROS 差速小车（ESP32-S3 / AT8236 / 霍尔编码器 / LSM6DS3 / 360° 2D LiDAR），Wi-Fi UDP micro-ROS ↔ Ubuntu 22.04 / ROS 2 Humble CycloneDDS。*

| 实验组 | 场景与配置 | Nav2 状态 / 耗时 | 2D LiDAR ICP 关键真值指标 | 对比 / 关键结论 |
|---|---|---:|---|---|
| **Group 1** | `1.20 m` 直线闭环（EKF + `slam_toolbox` + 陀螺标定） | `SUCCEEDED` / `8.89 s` | 终点误差 **`26.75 mm` / `0.181°`**（V2 基线 `8.49 mm / -0.067°`） | 双向 360° 标定 `k_g = 0.9941` 后航向残差降 **12×** |
| **Group 2** | C1 S 弯（`L=1.10 m, W=0.34 m`） / 90° 圆弧（`R=0.45 m`） | `SUCCEEDED` / `11.11 s` & `6.86 s` | 运动横向 RMS `20.62 mm` / `27.73 mm`；圆弧终角 `-89.931°` | 全程连续平顺巡航，无急停顿挫 |
| **Group 3** | `slam_toolbox` 在线建图 + 3 航点自主巡检（`4.638 m`） | `all_succeeded` / `44.63 s` | `505/505` ICP 步闭环一致：**`26.18 mm` / `0.259°`** | 含两次 180° Dubins 掉头；原始 `/odom` 漂移 `154.8 mm / 9.8°` |
| **Group 4** | S 弯 4 档实车消融（`A0` 纯 MPC → `A3` 完整 V2） | `A0 ABORTED` → **`A3 SUCCEEDED` (`9.94 s`)** | 终点位置误差 `909.76 mm`（A0 中止）→ **`10.87 mm`**，航向 `0.942°` | 逐项验证 `DelayPredictor` + `TerminalDocking` + `Yaw DOB` 增益 |
| **Group 5 (n=11)** | `1.20 m` 穿箱直线纯局部走廊绕障（左 3 + 右 8） | **`11/11 SUCCEEDED`** / `15.88 s` | 最小净距均值 **`110.37 mm`**，终点 **`30.86 mm / 1.284°`** | 100% 完成且零碰撞；对称中线盒同伦硬锁一次性通过 |
| **Phase B 2B-1** | `2.80 m` 长走廊双障碍交错 S 型连续绕行 | **`SUCCEEDED`** / `18.53 s` | `249` 帧 ICP 0 拒识：终点 **`62.77 mm` / `0.998°`** | 无全局重规划下连续 S 型绕过左右交错双箱并回轨停靠 |

完整实验数据、消融曲线（`fig1`–`fig5d`）与 Sim-to-Real 排障记录见 [`eval/realcar_v2/REALCAR_V2_REPORT.md`](eval/realcar_v2/REALCAR_V2_REPORT.md) 与 [`docs/phase_b_engineering_roadmap.md`](docs/phase_b_engineering_roadmap.md)。

---

## 系统架构

实车闭环由 **状态估计（EKF + SLAM）→ 走廊提取（`local_costmap`）→ 持久化 OSQP 局部 MPC → 双层安全保护** 构成：

```mermaid
flowchart LR
    PLAN["全局参考 / FollowPath<br/>(SmacPlannerHybrid)"] --> CORR["Frenet 动态走廊提取<br/>(local_costmap 254 致命格 + 同伦硬锁)"]
    CORR --> MPC["LinearMpcNav2Controller<br/>(C++17 持久化 OSQP L1+L2 软走廊)"]
    MPC --> COMP["DelayPredictor + Yaw DOB<br/>+ TerminalDocking"]
    COMP --> MUX["safety_mux_node<br/>(贴身硬件急停 ±21.8° / 0.14 m)"]
    MUX --> CAR["LEAP_ROS 实车底盘<br/>(ESP32-S3 / micro-ROS UDP)"]
    CAR -. "/odom (50Hz) + /imu (50Hz)" .-> EKF["robot_localization EKF<br/>(轮速 vx + 比例标定陀螺 vyaw)"]
    CAR -. "/scan (10Hz)" .-> SLAM["slam_toolbox<br/>(map → odom 闭环)"]
    EKF -. "odom → base_link" .-> MPC
    SLAM -. "map → odom" .-> MPC
```

---

## 核心算法与工程贡献

- **OSQP 求解器持久化热更新与步长解耦软走廊 QP**：固定 CSC 稀疏结构模板确保直道（$\kappa=0$）与弯道（$\kappa\neq 0$）切换免去重复 `osqp_setup()`；支持 `Ts = 0.10 s / cmd_dt = 0.05 s / N = 25` 步长解耦前瞻；采用跨步 3 步包络池化配点施加 $L_1+L_2$ 软走廊约束，关闭走廊时与原始 `2N` 变量 / `8N` 约束逐比特兼容。
- **全截面连通自由区间 + 同伦拓扑硬锁走廊提取器**：针对真实 2D LiDAR 仅扫描障碍物正面 1 格（`5 cm`）薄壁的特性，采用 `< 4 cm` 加密纵向包络采样消除薄壁漏检盲洞；引入 `0.22 m` 滞回奖励与同伦拓扑硬锁（已锁侧仍可通行时阻断单截面 `guide_ey` 多米诺翻边，堵死时 1 拍内瞬时切换），内部缓冲零堆分配复用，10 Hz 发布 `/corridor_markers` 供 RViz 实时观测。
- **实车动力学补偿与系统辨识**：固件 V2.1 统一 REP-103 与 `50 Hz` 稳态遥测；双向 360° 标定 IMU 陀螺比例因子（`k_g = 0.9941`）与轮径/轮距/执行器滞后，串联 `KinematicDelayPredictor`、`YawDisturbanceObserver` 与两段式 `TerminalDocking`，将实车 S 弯终点误差从 `909.76 mm` 降至 `10.87 mm`。
- **折返路径投影门、重捕获状态机与跨语言一致性**：`NORMAL → SEEKING → PROBATION → NORMAL` 统一策略模块与 `projection_parity`、`controller_parity`、`qp_golden` 等 `21/21` CTest 逐记录核对。

---

## 离线基准、横向对比与仿真回归基线

同套算法保留 Python 参考核心（`mpc_core/`，numpy dense ADMM）与 C++/OSQP 实时核心双实现，离线与 Gazebo 基线档案完整归档（索引见 [`results/README.md`](results/README.md)）：

### 离线演示与折返投影对照

| 参考核心离线闭环（`circle R=2`，理想速度跟踪） | 折返路径投影链回放对照（无状态 vs 状态化接受门） |
|---|---|
| ![参考核心 MPC 闭环——circle R=2](results/demo_20260909/circle_closed_loop.gif) | ![投影链回放对照](results/demo_20260909/projection_foldback_replay.png) |

### 控制器横向对比摘要（LTV-MPC vs Pure Pursuit，同植物/限幅/周期）

基于 `benchmark_tools/scripts/run_controller_compare.py`（完整数据见 [`docs/controller_compare.md`](docs/controller_compare.md)）：

| 典型工况 | LTV-MPC（无补偿 V0.3 基线） | Pure Pursuit（`Ld = 0.30 m`） | 工程启示（驱动 V2 架构演进） |
|---|---|---|---|
| **折返蛇形弯（`foldback`）** | `COMPLETED`，`e_y_rms = 19.9 mm`，控制量变化 `0.0141` | `COMPLETED`，`e_y_rms = 22.7 mm`，控制量变化 `0.0208` | 投影门有效抑制跨段跳变，MPC 轨迹更平滑 |
| **折返 + `0.15 s` 未建模滞后** | `STALL`（QP 不可行 `173` 次） | `COMPLETED`（几何追踪不依赖动力学前瞻） | 暴露模型失配瓶颈 → **V2 引入 `KinematicDelayPredictor` 彻底解决** |
| **局部通道障碍避让（Group 5）** | 原生支持 $L_1+L_2$ 软走廊约束与前瞻速度协同 | 仅沿固定前瞻点几何追踪，需依赖外层重规划 | MPC 无需重规划即可完成平滑贴边绕障 |

### 表 1：Python 参考核心 4-track 基线（无噪声、理想速度跟踪）

| track | 完成 | e_y_rms / m | e_y_p95 / m | e_y_max / m | e_psi_rms / rad | QP 失败 |
|---|---|---:|---:|---:|---:|---:|
| straight | COMPLETED | 0.000 | 0.000 | 0.000 | 0.000 | 0 |
| circle | COMPLETED | 0.004 | 0.005 | 0.005 | 0.003 | 0 |
| s_curve | COMPLETED | 0.073 | 0.229 | 0.255 | 0.069 | 0 |
| u_turn | COMPLETED | 0.090 | 0.248 | 0.255 | 0.083 | 0 |

### 表 2：Gazebo / TurtleBot3 闭环冒烟测试（circle，90 s）

| 指标 | 值 | 阈值 | 结果 |
|---|---:|---:|---:|
| 行驶距离 / m | 21.77 | ≥ 3.0 | PASS |
| 横向误差中位 / mm | 8.9 | ≤ 300 | PASS |
| 横向误差 p95 / mm | 34.4 | — | observed |
| 在带内比例 | 1.000 | ≥ 0.85 | PASS |
| QP 非零迭代占比 | 2658 / 2658 | — | observed |

来源：`results/ref_core_5run_baseline/benchmark_results.md` 与 `results/mpc_smoke_20260909/circle/tb3_smoke.json`（`v0.3.1-evidence`）。

---

## 构建、测试与实车复现

开启 C++ OSQP 求解器的标准 Release 构建命令（`eval/realcar_v2/REALCAR_V2_REPORT.md` 中 Group 1–5 全部实车数据均基于该配置）：

```bash
source /opt/ros/humble/setup.bash
cd ~/ros2_ws
colcon build --packages-select linear_mpc_controller --cmake-args \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=ON \
  -Dosqp_DIR=/path/to/osqp_install/lib/cmake/osqp
```

- **必须开启 `Release`**：Debug 模式下 Eigen / OSQP 路径会慢 5–10 倍，所有实时耗时指标均会失真。
- **多 worktree 提示**：若工作空间内存在额外 git worktree（如 `worktrees/linear_mpc_t07`），执行 `colcon build` 时需加上 `--base-paths src` 避免同名包冲突。
- **OSQP 依赖说明**：若系统已安装 `ros-$ROS_DISTRO-osqp-vendor`，`find_package(osqp)` 会自动解析，可省略 `-Dosqp_DIR`；C++ 后端依赖 **OSQP 0.6.x** 经典 C API（`osqp_setup`、`osqp_solve`、`info->status_val`），不兼容 OSQP 1.x。缺失时 `CMakeLists.txt` 会输出可执行的三选一修复指引。

### 回归测试与物理门禁

```bash
ctest --test-dir build/linear_mpc_controller --output-on-failure   # 21 项 CTest 回归
./build/linear_mpc_controller/v2_ablation_sim                      # A0-A3 + Group 5 物理与计时门禁
python3 -m pytest eval/test_eval_tools.py -q                       # 5 项 ICP / 辨识 / 批量汇总单测
```

- `controller_parity` 依赖 Python `osqp` 包（`pip install "osqp>=1,<2"`）与 C++ 求解器交叉核对；缺失时报 `No module named 'osqp'` 属环境缺包，非代码回归。
- `v2_ablation_sim` 将首拍冷启动（`osqp_setup()`）与稳态热更新分离统计，门禁采用跨机器稳定的双阈值：**稳态 `p50 < 500 us`**（回归探测主判）+ **稳态 `p95 < 1500 us`**（尾部兜底），`cold` 与 `p99` 仅作信息输出；在共享云端 CI 中可传 `--ci-mode` 仅校验确定性物理与求解不变量。实测约 190 拍稳态分布：WSL2 与 4 核 VM 下 `p50 = 249–359 us`、`p95 = 858–1067 us`、`p99 = 873–1640 us`。

### 无 ROS Python 快速复现

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
python -m pytest mpc_core trajectory_tools benchmark_tools test eval/test_eval_tools.py -q
```

### 实车启动命令

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888   # 小车经 Wi-Fi UDP 接入
ros2 launch linear_mpc_controller leap_realcar_v2_slam_nav2.launch.py
```

> 实车操作提示：重启或终止导航栈时需连带清理 `ros2 launch` 父进程，避免节点重名冲突；若 VM 桥接长时休眠导致 `local_costmap` TF 停滞，插件 `0.5 s` 陈旧位姿守卫会在发车前安全拦截，重启栈即可恢复（详见 [`docs/phase_b_engineering_roadmap.md`](docs/phase_b_engineering_roadmap.md)）。

---

## 已知限制与工程边界

- **低速室内运动学平台**：实车验收在室内差速小车（`v_max = 0.22 m/s`，巡航 `~0.18 m/s`）上完成，尚未覆盖高速轮胎侧偏动力学工况。
- **外部算力与 Wi-Fi UDP 通信**：当前架构为车端 ESP32-S3 经 2.4 GHz Wi-Fi UDP micro-ROS 接入外部 ROS 2 Humble 计算节点，未部署到板载 Linux；无线环境存在周期性拥塞时可能触发底盘 `300 ms` 租约看门狗保护刹停（建议使用独立 2.4 GHz 热点测试）。
- **无绝对航向外部观测**：通过双向 360° 标定 IMU 陀螺比例因子（`k_g = 0.9941`），直线工况航向残差已从 `~2.1°` 降至 `0.181°`（Group 5 `n=11` 均值 `1.284°`）；在更大尺度长距离运行中仍依赖 `slam_toolbox` 闭环抑制慢漂。
- **轨迹服务器需开环输入**：闭环参考（`ref_end ≈ ref_start`）会在 cycle 0 触发 `reference_complete`；`tb3_smoke.sh` 与实车 runner 已规避。
- **残差 RL 分支已冻结**：诚实负结果与复活条件归档于 `docs/residual_rl_postmortem.md`，当前所有公开实车与仿真指标均由纯确定性 C++ MPC 控制链产出。

---

## 技术文档索引

| 文件 | 内容 |
|---|---|
| `eval/realcar_v2/REALCAR_V2_REPORT.md` | LEAP_ROS 实车 V2/Phase B 闭环验证、系统辨识与 Group 1–5 真值报告 |
| `docs/phase_b_engineering_roadmap.md` | 陀螺比例标定、`n=11` 重复性统计、Sim-to-Real 排障闭环与 `2B-1` 长走廊验证 |
| `docs/mpc_model_derivation.md` | Frenet 误差、解析线性化、ZOH、凝聚 QP、降级阶梯 |
| `docs/reference_feasibility_final.md` | A3 / A4 / A5 终态验收（签名路径） |
| `docs/baseline_audit.md` | v0.2.1 冻结基线 + G1–G9 缺口审计 |
| `docs/controller_compare.md` | 同底盘/参考/限幅下 MPC vs Pure Pursuit |
| `docs/final_closeout_20260909.md` | TB3 冒烟测试收尾与开放问题 |
| `docs/ros2_interface_contract.md` | 话题 / 帧 / QoS / 完成 / 健康 / 单写者 |
| `docs/engineering_checklist.md` | 六项能力验收矩阵 |
| `docs/deploy_guide.md` | WSL2 单机部署与工作空间说明 |
| `docs/residual_rl_postmortem.md` | RL 分支冻结原因与复活条件 |

---

## 仓库结构

```
include/ src/ test/        C++17/Eigen/OSQP 实时核心（动态走廊同伦硬锁、Delay/DOB/Docking）+ 21 项 CTest
ros2/ launch/ config/      Nav2 控制器插件、EKF/SLAM/Nav2 实车配置、safety_mux 仲裁节点
firmware/leap_e8_v2/       LEAP_ROS ESP32-S3 固件 V2.1 补丁（REP-103、50Hz 遥测、自动重连）
eval/realcar_v2/           实车 Group 1–5 & Phase B n=11 评估脚本（2D LiDAR ICP）、真值 JSON 与对比图
tools/                     v2_ablation_sim 物理闭环门禁、跨语言对照与可视化脚本
mpc_core/                  ROS-free Python 参考核心（Frenet / 模型 / QP / MPC / 降级）
trajectory_tools/          参考轨迹生成 + 曲率 / 速度补全
benchmark_tools/           指标 + manifest + 离线基准脚本
docs/                      模型推导、可行性、Phase B 实车闭环与部署指南
results/                   历史离线基准、Gazebo 冒烟测试与归档证据（索引见 results/README.md）
```

---

## License

[Apache-2.0](LICENSE)
