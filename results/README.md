# `results/` 历史离线基准与仿真档案索引

本目录保留项目从 `v0.1` 至 `v0.3.1-evidence` 迭代过程中的离线核心基准、Gazebo / TurtleBot3 冒烟测试及消融实验产物，确保所有历史文档中的量化结论均可溯源复现。

> **当前 V2.1 实车闭环主线（Group 1–5 2D LiDAR ICP 真值报告、数据与对比图）请直接查看 [`../eval/realcar_v2/REALCAR_V2_REPORT.md`](../eval/realcar_v2/REALCAR_V2_REPORT.md)。**

---

## 目录分类导览

### 1. 演示动图与投影门对比（README 引用）
- `demo_20260909/`：Python 参考核心 `circle R=2` 离线闭环演示（`circle_closed_loop.gif`）及折返路径有状态/无状态投影链回放对比图（`projection_foldback_replay.png`）。

### 2. V0.3 离线核心基准与控制器横向对比
- `ref_core_baseline/` & `ref_core_5run_baseline/`：Python 参考核心 4-track（`straight` / `circle` / `s_curve` / `u_turn`）基准测试档案（20/20 COMPLETED，0 QP 失败）。
- `controller_compare/`：同物理模型/参考/限幅条件下 LTV-MPC 与 Pure Pursuit 的 5 场景横向对比 JSON 与汇总表（对应 [`../docs/controller_compare.md`](../docs/controller_compare.md)）。
- `ref_compare/`：同航点链下不同参考生成质量（`a8_cap`、`a8_nocap`、`lattice_frenet`、`hybrid_astar`）对跟踪性能的敏感度研究。

### 3. Gazebo / ROS 2 仿真闭环与系统集成里程碑
- `mpc_smoke_20260909/` & `mpc_baseline_ros/`：WSL2 + ROS 2 Jazzy + Gazebo Harmonic 下 TurtleBot3 闭环冒烟测试证据（直线与圆形跑道）。
- `b6_chain/`、`b6_replay/`、`b6_rerun_rect/`：Nav2 `controller_server` 插件集成阶段（B6B）的端到端测试记录。

### 4. 核心机制消融与可行性边界归档
- `a5b_projection_parity/` & `a8_replay/`：折返路径窗口化投影接受门（A5.1）与跨语言 C++/Python 逐拍对齐验证。
- `feasibility_matrix/` & `feasibility_regress/`：参考轨迹曲率/角速度可行性认证门（`certify_reference`）测试矩阵。
- `cpp_core/`、`attribution_study/`、`sysid_study/`：早期 C++ 核心求解器基准、误差归因与一阶滞后辨识存档。
- `eval_residual_c7_iter1/` & `eval_residual_c8_iter2/`：已冻结残差 RL 分支的诚实负结果实验归档（详见 [`../docs/residual_rl_postmortem.md`](../docs/residual_rl_postmortem.md)）。
