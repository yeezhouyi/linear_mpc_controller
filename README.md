# linear_mpc_controller

![ci](https://github.com/yeezhouyi/linear_mpc_controller/actions/workflows/ci.yml/badge.svg?branch=main)

面向差速移动机器人的 **C++17 持久化 OSQP 线性时变 MPC 局部规控器**（ROS 2 / Nav2 控制器插件 + Python 参考核心双实现）。项目覆盖从运动学建模、投影接受门/重捕获、延迟补偿、角速度扰动观测器（Yaw DOB）、两段式末端停靠（Terminal Docking）到 **`local_costmap` 实时 $L_1+L_2$ 软走廊动态绕障**的完整链路，并已在真实差速小车（LEAP_ROS：ESP32-S3 + 霍尔编码器 + 6-DoF IMU + 360° 2D LiDAR，ROS 2 Humble + EKF + `slam_toolbox` + Nav2）上完成 **Group 1–5 闭环实车验收**，全部实车指标由 2D LiDAR Point-to-Line ICP 真值（0 拒识帧）与物理尺测量交叉核验。

- **实时求解性能**：持久化 CSC 稀疏模板热更新 OSQP（首拍 1 次 `osqp_setup()`，后续零堆分配热更新），在 WSL2 与 4 核 Humble VM 上实测稳态求解中位数 **`p50 = 249–359 us`**（20 Hz / 50 ms 控制周期内占比 `< 1%`）。
- **端到端验证体系**：`21/21` CTest 跨语言/行为回归测试 + `4/4` Python 评估单测 + `v2_ablation_sim` 物理闭环门禁 + 实车 Group 1–5 真值实验（完整报告见 [`eval/realcar_v2/REALCAR_V2_REPORT.md`](eval/realcar_v2/REALCAR_V2_REPORT.md)）。

---

## 实车动态走廊绕障（Group 5 真值对比）

全局参考刻意下发**直接穿过实体障碍箱的直线路径**（`--allow-on-path-obstacle`），完全排除全局重规划介入，100% 由局部 `LinearMpcNav2Controller` 动态走廊软约束 QP 自主完成侧向绕障、贴边避让与回轨停靠（2D LiDAR ICP `ref_pose` 无累积漂移真值）：

| G5-a：障碍前缘 `0.81 m`（右绕，最小净距 **`76.97 mm`**，复现仿真 `79.43 mm`） | G5-b：障碍前缘 `0.69 m`（左绕，最小净距 **`55.53 mm`**，终点误差 `28.7 mm / 2.12°`） |
|---|---|
| ![Group 5a Real-Car Corridor Avoidance](eval/realcar_v2/plots/fig5_group5_corridor_avoidance.png) | ![Group 5b Real-Car Corridor Avoidance (0.69m)](eval/realcar_v2/plots/fig5b_group5_obstacle_069.png) |

---

## 实车闭环验证汇总（Group 1–5，2D LiDAR ICP 真值）

*硬件平台：LEAP_ROS 差速小车（ESP32-S3 / AT8236 / 霍尔编码器 / LSM6DS3 / 360° 2D LiDAR），Wi-Fi UDP micro-ROS ↔ Ubuntu 22.04 / ROS 2 Humble CycloneDDS。*

| 实验组 | 场景与配置 | Nav2 状态 / 耗时 | 2D LiDAR ICP 关键真值指标 | 对比 / 关键结论 |
|---|---|---:|---|---|
| **Group 1** | `1.20 m` 直线闭环（EKF + `slam_toolbox`） | `SUCCEEDED` / `9.61 s` | 终点误差 **`8.49 mm` / `-0.067°`**；横向 RMS `8.18 mm` | 相比纯 EKF（`58.78 mm`）终点精度提升 **6.9×** |
| **Group 2** | C1 S 弯（`L=1.10 m, W=0.34 m`） / 90° 圆弧（`R=0.45 m`） | `SUCCEEDED` / `11.11 s` & `6.86 s` | 运动横向 RMS `20.62 mm` / `27.73 mm`；圆弧终角 `-89.931°` | 全程连续平顺巡航，无急停顿挫 |
| **Group 3** | `slam_toolbox` 在线建图 + 3 航点自主巡检（`4.638 m`） | `all_succeeded` / `44.63 s` | `505/505` ICP 步闭环一致：**`26.18 mm` / `0.259°`** | 含两次 180° Dubins 掉头；原始 `/odom` 漂移 `154.8 mm / 9.8°` |
| **Group 4** | S 弯 4 档实车消融（`A0` 纯 MPC → `A3` 完整 V2） | `A0 ABORTED` → **`A3 SUCCEEDED` (`9.94 s`)** | 终点误差 `909.76 mm` → **`10.87 mm`（83.7×）**，航向 `0.942°` | 逐项验证 `DelayPredictor` + `TerminalDocking` + `Yaw DOB` 增益 |
| **Group 5a** | 穿箱直线纯局部走廊绕障（箱前缘 `0.81 m`，右绕） | `SUCCEEDED` / `15.89 s` | 最小车体净距 **`+76.97 mm`**，最大横摆 `286.9 mm`，终点 `46.0 mm / 2.24°` | 零碰撞；与物理仿真净距（`79.43 mm`）仅差 **`2.5 mm`** |
| **Group 5b** | 穿箱直线纯局部走廊绕障（箱前缘 `0.69 m`，左绕） | `SUCCEEDED` / `14.40 s` | 最小车体净距 **`+55.53 mm`**，最大横摆 `307.7 mm`，终点 `28.7 mm / 2.12°` | 零碰撞；原始轮速航向漂移 `-0.235°`，EKF 终点 `20.64 mm / 0.484°` |

完整实验数据、消融曲线（`fig1`–`fig4`）与 ICP `ref_pose` 方法论校正见 [`eval/realcar_v2/REALCAR_V2_REPORT.md`](eval/realcar_v2/REALCAR_V2_REPORT.md)。

---

## 系统架构

实车闭环由 **状态估计（EKF + SLAM）→ 走廊提取（`local_costmap`）→ 持久化 OSQP 局部 MPC → 双层安全保护** 构成：

```mermaid
flowchart LR
    PLAN["全局参考 / FollowPath<br/>(SmacPlannerHybrid)"] --> CORR["Frenet 动态走廊提取<br/>(local_costmap 254 致命格 + 迟滞)"]
    CORR --> MPC["LinearMpcNav2Controller<br/>(C++17 持久化 OSQP L1+L2 软走廊)"]
    MPC --> COMP["DelayPredictor + Yaw DOB<br/>+ TerminalDocking"]
    COMP --> MUX["safety_mux_node<br/>(贴身硬件急停 ±21.8° / 0.14 m)"]
    MUX --> CAR["LEAP_ROS 实车底盘<br/>(ESP32-S3 / micro-ROS UDP)"]
    CAR -. "/odom (50Hz) + /imu (50Hz)" .-> EKF["robot_localization EKF<br/>(轮速 vx + 标定陀螺 vyaw)"]
    CAR -. "/scan (10Hz)" .-> SLAM["slam_toolbox<br/>(map → odom 闭环)"]
    EKF -. "odom → base_link" .-> MPC
    SLAM -. "map → odom" .-> MPC
```

---

## 核心算法与工程贡献

- **持久化零堆分配热更新 OSQP 与步长解耦软走廊 QP**：固定 CSC 稀疏结构模板确保直道（$\kappa=0$）与弯道（$\kappa\neq 0$）切换零重分配；支持 `Ts = 0.10 s / cmd_dt = 0.05 s / N = 25` 步长解耦前瞻；采用跨步 3 步包络池化配点施加 $L_1+L_2$ 软走廊约束，关闭走廊时与原始 `2N` 变量 / `8N` 约束逐比特兼容。
- **全截面连通自由区间 + 同伦迟滞走廊提取器**：含车体前后纵向包络（`±r_lon`）与 `8 cm` 选边迟滞奖励，解决正中障碍箱前 $d=0$ 锁死、左右跳变及车尾提前回切擦碰箱角问题，10 Hz 发布 `/corridor_markers` 供 RViz 实时观测。
- **实车动力学补偿与系统辨识**：固件 V2.1 统一 REP-103 与 `50 Hz` 稳态遥测；标定轮径/轮距与执行器滞后，串联 `KinematicDelayPredictor`、`YawDisturbanceObserver` 与两段式 `TerminalDocking`，将实车 S 弯终点误差从 `909.76 mm` 降至 `10.87 mm`。
- **折返路径投影门、重捕获状态机与跨语言一致性**：`NORMAL → SEEKING → PROBATION → NORMAL` 统一策略模块与 `projection_parity`、`controller_parity`、`qp_golden` 等 `21/21` CTest 逐记录核对。

---

## 离线基准与仿真回归基线

同套算法保留 Python 参考核心（`mpc_core/`，numpy dense ADMM）与 C++/OSQP 实时核心双实现，离线与 Gazebo 基线档案完整归档：

### 离线演示与折返投影对照

| 参考核心离线闭环（`circle R=2`，理想速度跟踪） | 折返路径投影链回放对照（无状态 vs 状态化接受门） |
|---|---|
| ![参考核心 MPC 闭环——circle R=2](results/demo_20260909/circle_closed_loop.gif) | ![投影链回放对照](results/demo_20260909/projection_foldback_replay.png) |

### 表 1：Python 参考核心 4-track 基线（无噪声、理想速度跟踪）

| track | 完成 | e_y_rms / m | e_y_p95 / m | e_y_max / m | e_psi_rms / rad | QP 失败 |
|---|---|---|---|---|---|---|
| straight | COMPLETED | 0.122 | 0.349 | 0.355 | 0.107 | 0 |
| circle (R=2) | COMPLETED | 0.055 | 0.160 | 0.248 | 0.058 | 0 |
| s_curve | COMPLETED | 0.073 | 0.229 | 0.255 | 0.069 | 0 |
| u_turn | COMPLETED | 0.090 | 0.248 | 0.255 | 0.083 | 0 |

### 表 2：Gazebo / TurtleBot3 闭环冒烟测试（circle，90 s）

| 指标 | 值 | 阈值 | 结果 |
|---|---:|---:|---|
| 行驶距离 / m | 21.77 | ≥ 3.0 | PASS |
| 横向误差中位 / mm | 8.9 | ≤ 300 | PASS |
| 横向误差 p95 / mm | 34.4 | — | observed |
| 在带内比例 | 1.000 | ≥ 0.85 | PASS |
| QP 非零迭代占比 | 2658 / 2658 | — | observed |

来源：`results/ref_core_5run_baseline/benchmark_results.md` 与 `results/mpc_smoke_20260909/circle/tb3_smoke.json`（`v0.3.1-evidence`）。

---

## Build and OSQP reproducibility

Release build with the C++ solver enabled. This is the configuration every
Group 1-5 real-car number in `eval/realcar_v2/REALCAR_V2_REPORT.md` was produced
with:

```bash
source /opt/ros/humble/setup.bash
colcon build --packages-select linear_mpc_controller --cmake-args \
  -DCMAKE_BUILD_TYPE=Release \
  -DBUILD_TESTING=ON \
  -Dosqp_DIR=/path/to/osqp_install/lib/cmake/osqp
```

- `Release` matters. A Debug build of the Eigen/OSQP path is 5-10x slower and the
  timing figures become meaningless.
- If your workspace contains extra git worktrees (e.g. `worktrees/linear_mpc_t07`),
  pass `--base-paths src` to `colcon build` to avoid duplicate-package errors.
- `-Dosqp_DIR` is only needed when the ROS vendor package is absent. With
  `ros-$ROS_DISTRO-osqp-vendor` installed, `find_package(osqp)` resolves it and the
  flag can be dropped. `CMakeLists.txt` now fails with an actionable message when
  neither is available.
- The C++ backend needs the OSQP **0.6.x** classic C API (`osqp_setup`,
  `osqp_solve`, `info->status_val`). OSQP 1.x is not API compatible.

Tests:

```bash
ctest --test-dir build/linear_mpc_controller --output-on-failure   # 21 tests
./build/linear_mpc_controller/v2_ablation_sim                      # A0-A3 + Group 5 gate
python3 -m pytest eval/test_eval_tools.py -q                       # 4 tests
```

- `controller_parity` needs the Python `osqp` package
  (`pip install "osqp>=1,<2"`). It cross-checks the C++ solver against the Python
  `OsqpQp`. Without it the test fails with `No module named 'osqp'`, which is an
  environment issue, not a code regression.
- `v2_ablation_sim` prints cold start and steady-state p50/p95/p99. The realtime
  gate is two-sided and deliberately machine-robust:
  **steady-state p50 < 500 us** (the regression detector, since the median barely
  moves between machines) and **steady-state p95 < 1500 us** (a loose sanity
  bound on the tail). The cold-start cycle (the single `osqp_setup()`) and p99 are
  informational only. Measured spread with roughly 190 samples: p50 stays inside
  249-359 us across desktop WSL2 and a 4-core VM, while p95 ranges
  858-1067 us and p99 ranges 873-1640 us purely from OS scheduling.

ROS-free Python quick reproduction:

```bash
python3 -m venv .venv && source .venv/bin/activate
pip install -r requirements.txt
python -m pytest mpc_core trajectory_tools benchmark_tools test -q
```

Real-car launch:

```bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ros2 run micro_ros_agent micro_ros_agent udp4 --port 8888   # the car joins over Wi-Fi UDP
ros2 launch linear_mpc_controller leap_realcar_v2_slam_nav2.launch.py
```

Restart the stack before each run: `controller_server`'s tf2 buffer freezes after
roughly 7-8 minutes of uptime, after which every `FollowPath` aborts with a stale
robot pose TF. Details and the second launch pitfall are in
`eval/realcar_v2/REALCAR_V2_REPORT.md`.

---

## 已知限制与工程边界

- **低速室内运动学平台**：实车验收在室内差速小车（`v_max = 0.22 m/s`，巡航 `~0.18 m/s`）上完成，尚未覆盖高速轮胎侧偏动力学工况。
- **外部算力与 Wi-Fi UDP 通信**：当前架构为车端 ESP32-S3 经 2.4 GHz Wi-Fi UDP micro-ROS 接入外部 ROS 2 Humble 计算节点，未部署到板载 Linux；同时 `controller_server` 的 tf2 缓冲区在运行约 7–8 分钟后存在已知冻结问题，每次实车测试前需重启导航栈。
- **纯陀螺积分航向残差**：EKF 仅融合轮速 `vx` 与 IMU `vyaw`（无绝对航向观测源），Group 5 绕障两趟实车均存在约 `2.1–2.2°` 的系统性终点航向残差（详见 `eval/realcar_v2/REALCAR_V2_REPORT.md`）。
- **轨迹服务器需开环输入**：闭环参考（`ref_end ≈ ref_start`）会在 cycle 0 触发 `reference_complete`；`tb3_smoke.sh` 与实车 runner 已规避。
- **残差 RL 分支已冻结**：诚实负结果与复活条件归档于 `docs/residual_rl_postmortem.md`，当前所有公开实车与仿真指标均由纯确定性 C++ MPC 控制链产出。

---

## 技术文档索引

| 文件 | 内容 |
|---|---|
| `eval/realcar_v2/REALCAR_V2_REPORT.md` | LEAP_ROS 实车 V2 闭环验证、系统辨识与 Group 1–5 真值报告 |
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
include/ src/ test/        C++17/Eigen/OSQP 实时核心（动态走廊、Delay/DOB/Docking）+ 21 项 CTest
ros2/ launch/ config/      Nav2 控制器插件、EKF/SLAM/Nav2 实车配置、safety_mux 仲裁节点
firmware/leap_e8_v2/       LEAP_ROS ESP32-S3 固件 V2.1 补丁（REP-103、50Hz 遥测、自动重连）
eval/realcar_v2/           实车 Group 1–5 评估脚本（2D LiDAR ICP）、真值 JSON 与对比图
tools/                     v2_ablation_sim 物理闭环门禁、跨语言对照与可视化脚本
mpc_core/                  ROS-free Python 参考核心（Frenet / 模型 / QP / MPC / 降级）
trajectory_tools/          参考轨迹生成 + 曲率 / 速度补全
benchmark_tools/           指标 + manifest + 离线基准脚本
docs/                      模型推导、可行性、工程审计与部署指南
results/                   历史离线基准、Gazebo 冒烟测试与归档证据
```

---

## License

Apache-2.0
