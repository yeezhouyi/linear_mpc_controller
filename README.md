# linear_mpc_controller

![ci](https://github.com/yeezhouyi/linear_mpc_controller/actions/workflows/ci.yml/badge.svg?branch=main)

面向差速移动机器人的线性时变 MPC 跟踪控制器，提供 Python 参考实现与 C++/Eigen/OSQP 实现。重点研究折返路径的投影错配、参考可行性与故障恢复，已开展离线测试及 ROS 2/Gazebo 独立场景验证，**实机传感器与底盘基础验证已有记录，MPC 实车自主路线验收尚未完成**。

同套算法有意实现两遍：Python 参考核心（`mpc_core/`，numpy dense ADMM）作为测试与基准的参考实现；C++/OSQP 核心（`include/` + `src/`，Eigen）是 ROS 2 节点链接的实时实现，每个 `ctest` 周期都会与 Python 版互相核对。


## 从算法到真实小车的系统集成

控制器已作为外部算法依赖接入 ROS 2 小车工程。两个仓库共同构成定位、规划、跟踪、指令仲裁与反馈链路：本仓库保存控制核心；[ROS 2 系统集成入口](https://github.com/yeezhouyi/ros2_tunnel_explorer/tree/coverage-cleaning-track/integrations/leap_mpc)保存桥接节点、Nav2/SLAM 配置、动作协调与命令 guard。

- **算法能力**：LTV MPC、凝聚 QP、速度/加速度约束、投影接受门与重捕获；Python ADMM 保留为历史参考，新增可注入的 Python OSQP 后端供桥接使用，C++ OSQP 依赖独立。
- **工程能力**：对接真实里程计和激光、隔离原始与工程坐标系、将 Nav2 的 map 路径变换为 MPC 参考、处理短路径与终点状态、隔离候选命令和物理输出。
- **证据边界**：真实小车静止 SLAM 拓扑和监督短脉冲有本地记录；Nav2→MPC→guard 的运动闭环记录使用仿真被控对象，三段中 2 段成功。不能据此声称实车完成连续自主路线，MCU 失联停车也尚未验收。

先看[实机排障与证据索引](https://github.com/yeezhouyi/ros2_tunnel_explorer/blob/coverage-cleaning-track/integrations/leap_mpc/docs/evidence.md)，再看本仓库的算法对照。集成分支为 `feat/vm-integration-20261007`，默认分支可能尚未包含这些更新。

Python 验证无需 ROS：

```bash
python3 -m venv .venv
source .venv/bin/activate
pip install -r requirements.txt
python -m pytest mpc_core trajectory_tools benchmark_tools mpc_rl_env system_identification test -o addopts= -q
```

ROS 2 Jazzy 构建时使用同一 Python 环境：`colcon build --packages-select linear_mpc_controller --cmake-args -DPython3_EXECUTABLE="$VIRTUAL_ENV/bin/python3"`。Humble 实机配置的部署复验单独记录在系统仓库。

## 演示

下方动图是参考核心（Python / numpy ADMM，无噪声、理想速度跟踪）在 `circle R=2` 基准上的离线闭环回放：

![参考核心 MPC 闭环——circle R=2（理想速度跟踪，非 Gazebo）](results/demo_20260909/circle_closed_loop.gif)

> Python 参考核心的离线闭环演示，采用理想速度跟踪模型；**不是** Gazebo 录像或实机实验。Gazebo / TurtleBot3 仿真数字见 [关键结果](#关键结果)。

```bash
# 复现动图（无需 ROS 2）：
python tools/make_circle_demo.py
# 产物：results/demo_20260909/circle_closed_loop.{json,gif}
```

### 折返路径投影错配 —— 投影链回放对照

![投影链回放对照——折返路径同一位姿序列下，无状态最近点投影 vs 状态化投影+接受门（replay, 非闭环性能对比）](results/demo_20260909/projection_foldback_replay.png)

> 同一姿态序列（含人为横向扰动与一次绑架拍）由参考核心分别送入 `controller_projection_mode="global"`（无状态最近点投影，每拍直接接受）与 `"windowed"`（窗口+朝向门+A5.1 接受门+A4.2 重捕获）两条**真实**投影链回放。橙色=无状态链跨股跳变与跳变带回的"伪进度"；绿色=状态化链拒绝跳变→SEEKING 归零→提交→PROBATION 限速→恢复。**这是投影模块的回放对照，不是两个控制器的闭环性能对比**：左图跳变位置展示几何投影错配，右图同时给出被接受门拒绝、重捕获与恢复的过程。证据 JSON：`results/demo_20260909/projection_foldback_replay.json`。

```bash
# 复现折返投影对照图（无需 ROS 2）：
python tools/make_projection_figure.py
# 产物：results/demo_20260909/projection_foldback_replay.{json,png}
```

---

## 三个核心贡献

- **处理折返与邻近路径段的投影错配**：机器人沿折返/回环路径行驶时，邻近或重叠的路径段会让"当前应跟踪哪一段"产生歧义，直接投影会使误差基准与速度指令跳变。状态化投影门在段之间做一致性选择，把这类**几何投影错配**从跟踪误差中分离出来。这与"参考本身是否运动学可行"是两个不同问题——拒绝不可行参考属于下一条的工具链，不由投影门承担（行为由 C++/Python 跨语言对照与行为测试固定，见 [技术文档索引](#技术文档索引)）。
- **实现状态化接受门与重捕获**：NORMAL→SEEKING→PROBATION→NORMAL 的闭环恢复由同一公共策略模块（`safety/qp_fail_monitor.hpp` + `safety/reacquire_command.hpp`）驱动，行为测试覆盖了"SEEKING 不跑 QP、PROBATION 真跑 QP 且连续失败有界退出、观察期时长与输出边界"。ROS-free 单元 + 真实 OSQP 行为测试 16/16 通过。
- **提供参考可行性检查与速度规划工具，并验证跨语言一致性**：`certify_reference`（运动学可行性）与 `speed_profile`（速度规划）作为工具，用于参考核心的**离线验证流程**；ROS 路径入口经 C++ 轨迹适配（reshape + 速度约束）接入，是否把完整认证流程接到入口由调用方保证。同一参考喂入 Python 与 C++ 两个核心，`projection_parity`、`projection_golden`、`window_tail_parity`、`adapter_speed_parity` 四组对照随 ctest 门逐记录核对（见 [快速复现](#快速复现)）。

---

## 架构

控制器本体是一条闭环反馈，不是直线：

```mermaid
flowchart LR
    REF["参考路径"] --> ADAPT["轨迹适配<br/>(reshape · 速度约束)"]
    ADAPT --> MPC["线性 MPC<br/>(LTV + 凝聚 QP，OSQP 后端)"]
    MPC --> ARB["速度仲裁"]
    ARB --> CHASSIS["仿真底盘<br/>(Gazebo / TurtleBot3)"]
    CHASSIS -. 状态反馈 .-> MPC
    CHASSIS -. /odom .-> GATE["安全门<br/>(重捕获 · 投影 · odom 陈旧检测)"]
    GATE -. 可行性 / 状态 .-> MPC
    GATE -. 异常 .-> ARB
```

- 主链：**参考路径 → 轨迹适配 → MPC → 速度仲裁 → 仿真底盘**，底盘状态（位置、速度、`/odom`）回灌到 MPC 与安全门。
- 安全门是另一条小回路，它把"投影 / 重捕获 / odom 陈旧检测"三类异常汇到一起仲裁，而不是每个异常独立降级。
- **Nav2 插件集成**（独立小图，不在主链上）：

  ```mermaid
  flowchart LR
    PLANNER["上层规划<br/>(sister repo)"] -. Nav2 plugin .-> THIS["linear_mpc_controller"]
    style THIS stroke-dasharray: 4 3
    style PLANNER stroke-dasharray: 4 3
  ```
  与姐妹仓库 `ros2_tunnel_explorer` 的端到端连接**未完成验证**（见 [已知限制](#已知限制)）。

---

## 关键结果

### 表 1：参考核心 4-track 基线
*条件：纯 MPC、无传感器噪声、无 ROS 2；理想速度跟踪。*

| track | 完成 | e_y_rms / m | e_y_p95 / m | e_y_max / m | e_psi_rms / rad | QP 失败 |
|---|---|---|---|---|---|---|
| straight | COMPLETED | 0.122 | 0.349 | 0.355 | 0.107 | 0 |
| circle (R=2) | COMPLETED | 0.055 | 0.160 | 0.248 | 0.058 | 0 |
| s_curve | COMPLETED | 0.073 | 0.229 | 0.255 | 0.069 | 0 |
| u_turn | COMPLETED | 0.090 | 0.248 | 0.255 | 0.083 | 0 |

命令：`python benchmark_tools/scripts/run_reference_benchmark.py --runs 1 --outdir outputs/bench_ref`。完整 5 跑档案（20/20 COMPLETED、QP 失败 0）：`results/ref_core_5run_baseline/benchmark_results.md`。

### 表 2：Gazebo / TurtleBot3 闭环冒烟测试（circle）
*条件：WSL2 + ROS 2 Jazzy + colcon + Gazebo Harmonic，circle 跑道，90 s。*

| 指标 | 值 | 阈值 | 结果 |
|---|---|---|---|
| 行驶距离 / m | 21.77 | ≥ 3.0 | PASS |
| 横向误差中位 / mm | 8.9 | ≤ 300 | PASS |
| 横向误差 p95 / mm | 34.4 | — | observed |
| 在带内比例 | 1.000 | ≥ 0.85 | PASS |
| QP 非零迭代占比 | 2658 / 2658 | — | observed |

来源：`results/mpc_smoke_20260909/circle/tb3_smoke.json`（`v0.3.1-evidence` 标签）。SHA 钉死、可由 `bash scripts/tb3_smoke.sh` 复现。直线证据：`results/mpc_smoke_20260909/straight/`。

其余数字（C++ vs Python 逐记录对照、`feasibility_guard` 4 几何矩阵）按需在 [技术文档索引](#技术文档索引) 查阅。

---

## 快速复现

```bash
# 1) ROS-free Python（Windows / Linux，仅需 numpy + pyyaml + pytest）
python -m pytest mpc_core trajectory_tools benchmark_tools test -q
python benchmark_tools/scripts/run_reference_benchmark.py --runs 1 --outdir outputs/bench_ref
python tools/make_circle_demo.py        # → results/demo_20260909/circle_closed_loop.gif
python tools/make_projection_figure.py  # → results/demo_20260909/projection_foldback_replay.png

# 2) WSL2 / ROS 2 Jazzy（colcon + OSQP）
cd ~/ros2_ws
colcon build --packages-select linear_mpc_controller
source install/setup.bash
ctest --test-dir build/linear_mpc_controller --output-on-failure
bash src/linear_mpc_controller/scripts/tb3_smoke.sh     # Gazebo circle 冒烟测试
```

---

## 已知限制

- **未做实机验证**——数字分别来自 Python 离线实验与 Gazebo 仿真（表 1 / 动图为 Python 参考核心，表 2 为 Gazebo / TurtleBot3）；徽章反映 CI 状态而非硬件跑。
- **0.15 s 未建模执行器滞后**——在激进阈值下会卡死 MPC（见 `results/controller_compare/`）。当前版本未做在线滞后补偿，比较脚本与阈值留待下一轮。
- **轨迹服务器必须开环**——闭环参考（circle / u-turn `ref_end ≈ ref_start`）会让 `reference_complete` 在 cycle 0 触发，控制器无法起步。`tb3_smoke.sh` 已处理。
- **离线验证流程要求参考先通过可行门**——示例 250 点路径有 16 点超 `ω_max`；参考核心的离线验证先经 `certify_reference` + `speed_profile` 再喂入 MPC。ROS 路径入口经 C++ 轨迹适配施加速度约束，是否把完整认证流程接到入口由调用方保证。
- **Nav2 插件集成未与姐妹仓库端到端贯通**——`linear_mpc_controller` 独立验证；正式覆盖链用 Nav2 RotationShim + DWB（见姐妹仓库 [关键结果](https://github.com/yeezhouyi/ros2_tunnel_explorer#关键结果)）。
- **残差 RL 分支已冻结**，不属于公开声明（postmortem 与复活条件见 `docs/residual_rl_postmortem.md`）。

---

## 技术文档索引

> 首屏只要求读完以上。下面是工程档案，按"先用结论、过程可查"原则归档到 `docs/`。

| 文件 | 内容 |
|---|---|
| `docs/mpc_model_derivation.md` | Frenet 误差、解析线性化、ZOH、凝聚 QP、降级阶梯 |
| `docs/reference_feasibility_final.md` | A3 / A4 / A5 终态验收（签名路径） |
| `docs/baseline_audit.md` | v0.2.1 冻结基线 + G1–G9 缺口审计 |
| `docs/controller_compare.md` | 同底盘/参考/限幅下 MPC vs Pure Pursuit |
| `docs/final_closeout_20260909.md` | TB3 冒烟测试收尾与开放问题 |
| `docs/ros2_interface_contract.md` | 话题 / 帧 / QoS / 完成 / 健康 / 单写者 |
| `docs/engineering_checklist.md` | 六项能力验收矩阵 |
| `docs/b6_demo.md` | B6 端到端录像（仿真） |
| `docs/deploy_guide.md` | 部署指南 |
| `docs/residual_rl_postmortem.md` | RL 分支冻结原因与复活条件 |

封板与归档标签：`v0.3.0-engineered` @ `d920f4c`（参考可行性收尾）、`v0.3.1-evidence` @ `fdc2405`（TB3 smoke circle 证据）。

公开数字按来源分开归档：表 1 见 `results/ref_core_5run_baseline/benchmark_results.md`，表 2 见 `results/mpc_smoke_20260909/circle/tb3_smoke.json`（均为本仓库冒烟/离线产物）；姐妹仓库 `seal_results.json` 只描述其覆盖链。

---

## 仓库结构

```
mpc_core/                  ROS-free Python 参考核心（Frenet / 模型 / QP / MPC / 降级 / episode）
trajectory_tools/          参考轨迹生成 + 曲率 / 速度补全
benchmark_tools/           指标 + manifest + 离线基准脚本
mpc_rl_env/                冻结的 fast-env / SB3 适配器（保留但不属公开声明）
system_identification/     一阶滞后 + 延迟拟合（仅仿真）
include/ src/ test/        C++/Eigen 核心 + ctest（WSL2）
ros2/ launch/ config/ worlds/ maps/    ROS 2 骨架（适配器 / 仲裁器 / Nav2 插件）
tools/                     跨语言对照 + 演示动图生成器 + 投影回放对照图生成器 + dump 工具
docs/                      模型 / 可行性 / 控制器对比 / 工程审计（见上）
results/                   参考核心档案、冒烟测试、动图、归档 diff
```

---

## License

Apache-2.0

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
  260-305 us on both a desktop WSL2 machine and a 4-core VM, while p95 ranges
  876-1067 us and p99 ranges 997-1584 us purely from OS scheduling. A p99 gate on
  that basis is a false-negative generator: it rejected a good build 3 times out
  of 4 on the desktop. A real regression does move the median, so gating on p50
  still catches one.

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
