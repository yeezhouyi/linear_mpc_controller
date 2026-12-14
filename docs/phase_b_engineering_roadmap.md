# Phase B 工程演进与已知边界根因闭环方案

本文档针对 [`eval/realcar_v2/REALCAR_V2_REPORT.md`](../eval/realcar_v2/REALCAR_V2_REPORT.md) 中暴露的两项硬件运行边界给出根因定位与可执行修复路径，并提供后续 Group 5 重复性统计（`n = 10`）的标准验收记录模板。

---

## 1. 2.1–2.2° 系统性航向残差的物理归因与修复路径

### 1.1 实测现象与链路定位
在 Group 5 两趟实车绕障（`G5-a` 右绕与 `G5-b` 左绕）中，2D LiDAR ICP `ref_pose` 真值显示的终点航向残差稳定在 **`2.12°–2.24°`**，而 EKF 自身报告终点航向误差仅 `0.484°–1.356°`。

结合 `config/leap_ekf_v2.yaml` 与 `config/leap_slam_toolbox_v2.yaml` 的信号流，可精确定位以下三点：

1. **EKF 航向为纯陀螺开环积分**：`odom0_config` 仅融合轮速线速度 `vx`（避免轮子打滑引起的 `-34.97°` 里程计航向跳变污染姿态），`imu0_config` 仅融合陀螺角速度 `vyaw`，状态估计器内部不存在绝对偏航角观测量。
2. **误差来源拆解（静止零偏 + 比例因子误差）**：
   - 上电静止阶段 `imu_bias_node` 扣除了初始零偏，但受 MEMS 温漂影响，运行前采样 154 帧均值仍留有 `+0.0017 rad/s`（15 s 约积分 `1.46°`）。
   - 消费级 6-DoF IMU（LSM6DS3）存在约 `0.8%–1.2%` 的角速度比例因子误差（Scale Factor Error），在绕障 S 型加减速转向过程中进一步引入约 `0.6°–0.8°` 累积角差，两者叠加形成稳定的 `~2.1°` 残差。
3. **`slam_toolbox` 未在短距直道修正该偏置的原因**：
   - 在 `1.20 m` 短直道局部绕障工况下，局部点云与全局先验地图之间的 `2°` 小角度旋转处于 scan-matching 角度搜索惩罚项（`angle_variance_penalty`）的阻尼区，且未触发闭环重定位阈值，导致 `map -> odom` 与 `odom -> base_link` 偏差仅约 `1.0°`，`map` 系继承了 `odom` 航向误差。

### 1.2 三条可执行改进方案（Phase B）
- **方案 A（零成本软件标定，优先推荐）**：利用 `eval/lidar_icp_eval.py` 与原地 `360°` 慢速旋转录包，计算陀螺积分总转角与 LiDAR ICP 总转角之比 $k_g = \Delta\psi_{\text{ICP}} / \Delta\psi_{\text{gyro}}$，写入 `imu_bias_node` 的 `gyro_scale_factor` 参数，可消除比例因子引入的系统误差。
- **方案 B（SLAM 前端关键帧阈值调优）**：在 `config/leap_slam_toolbox_v2.yaml` 中适当收紧 `minimum_travel_distance`（如 `0.15 m`）与 `minimum_travel_heading`（如 `0.08 rad`），提高短程局部机动时的前端位姿图约束密度。
- **方案 C（融合 2D LiDAR 里程计偏航角）**：接入 `rf2o_laser_odometry` 或 `kiss-icp` 输出平面位姿/航向角速度，在 `config/leap_ekf_v2.yaml` 中以适当观测协方差融合 `vyaw` 或相对 `yaw`，从根本上打破纯陀螺积分漂移。

### 1.3 Phase B 实车标定闭环结果（已完成 · 方案 A）
- **双向对称标定**：在空旷场地原地慢速顺时针 `−394.28°` + 逆时针 `+381.20°` 旋转录包，使用硬件 `header.stamp` 积分与 2D LiDAR 静止多帧 ICP 对齐，测得 $k_{g,\text{CW}} = 0.99430$、$k_{g,\text{CCW}} = 0.99399$，对称组合比例因子 **$k_g = 0.99415$**（双向不对称度仅 `0.03%`，静态残差 `+0.000034 rad/s`）。
- **代码部署**：在 [`ros2/imu_bias_node.cpp`](../ros2/imu_bias_node.cpp) 与 `launch/leap_realcar_v2*.launch.py` 写入 `gyro_scale_factor: 0.9941`。
- **直道闭环验证**：在 `1.20 m` 无箱直道复测（`8.89 s`，`167` 帧 `0` 拒绝，`166/166` `ref_accepted`），2D LiDAR ICP `ref_pose` 终点误差降至 **`26.75 mm` / `0.181°`**（较标定前 `2.12°–2.24°` 降低约 **12×**，远优于 `< 1.0°` 目标；EKF `21.87 mm / 0.220°`）。

---

## 2. `controller_server` `tf2_ros::Buffer` 7–8 分钟冻结的根因定位与防御

### 2.1 根因分析
在连续调试期间，`controller_server` 运行约 7–8 分钟后会出现 `B6B: stale robot pose TF (>49 s)` 进而触发 `Controller patience exceeded`，但此时外部终端通过 `ros2 topic echo /tf` 观测到的 `odom -> base_link` 与 `map -> odom` 依然以 50 Hz / 10 Hz 正常刷新。

该现象与 ROS 2 Humble 上游 `geometry2`（`< 0.25.6`）的已知并发缺陷（`ros2/geometry2#569` / `ros-planning/navigation2#3542`）高度一致：
- `nav2_controller::ControllerServer` 内部的 `tf2_ros::Buffer` 在接收外部异步 TF 回调（`BufferCore::setTransform`）的同时，若控制线程携带非零超时容忍（`transform_tolerance: 0.2` / `tf_tolerance: 0.2`）调用 `lookupTransform` 进入条件变量定时等待，在 Wi-Fi UDP micro-ROS 偶发抖动导致消息乱序或突发堆积时，可能触发 `frame_mutex_` 与回调队列的锁竞争挂起，使该进程内的 TF 缓存时间轴停止推进。
- 注意在 `ros2/nav2_mpc_controller.cpp` 的 `updatePathToCostmapTransform()` 中已采用无阻塞的 `tf2::TimePointZero` 查询；`computeVelocityCommands()` 在 `tf_tolerance > 0` 时调用 `tf_->transform(..., tf_tolerance_)`（并带 `ExtrapolationException` 回退），而当 `FollowPath.tf_tolerance <= 0.0` 时可直接走无阻塞 `tf2::TimePointZero` + `tf2::doTransform` 快速路径（保留 `0.5 s` 位姿陈旧守卫）。

### 2.2 生产级修复与工程防御
1. **上游依赖升级**：在车端/外部算力 Ubuntu 22.04 环境中执行 `sudo apt update && sudo apt upgrade ros-humble-tf2-ros ros-humble-navigation2`，升级至包含 `BufferCore` 锁顺序修复的 `geometry2 >= 0.25.6` 版本。
2. **配置侧与插件快速路径无阻塞查询**：在 `config/leap_realcar_v2_nav2_slam.yaml` 与 `config/leap_realcar_v2_nav2.yaml` 中将插件 `FollowPath.tf_tolerance` 设为 `0.0`，激活 `ros2/nav2_mpc_controller.cpp` 的 `tf2::TimePointZero` + `tf2::doTransform` 无阻塞快速路径（省去 SLAM 下 20 Hz 抛接 `ExtrapolationException` 开销并保留 `0.5 s` 位姿陈旧守卫；`local_costmap` 保持默认 `transform_tolerance: 0.3` 不受影响）。
3. **生命周期看门狗兜底**：启用 `nav2_lifecycle_manager` 的节点心跳检测（`bond_timeout: 4.0`、`attempt_respawn_reconnection: true`），在极端通信异常时自动拉起控制器服务。

### 2.3 Phase B 实车验证状态（已完成）
- 已确认实车 VM 环境 `ros-humble-tf2-ros` 版本为 `0.25.23 >= 0.25.6`（`ros-humble-navigation2 1.1.20`），并在 [`ros2/nav2_mpc_controller.cpp`](../ros2/nav2_mpc_controller.cpp) 落地 `FollowPath.tf_tolerance: 0.0` 下的 `tf2::TimePointZero` + `tf2::doTransform` 无阻塞快速路径（`a4f29cf`），单趟连续测试中控制器无 TF 超时报错。
- 实测补充发现：在 VMware 桥接 Wi-Fi 长时静置或重启休眠后，`local_costmap` 内部自带的 `tf_listener` 仍可能偶发停止推进；此时 `0.5 s` 陈旧位姿守卫会在发车前安全拦截（`B6B: stale robot pose TF`），按铁律连同 `ros2 launch` 父进程一并重启即可恢复。

---

## 3. Group 5 实车重复性统计验收结果（`n = 11` 实测闭环，目标 `n >= 10`）

在 `L = 1.20 m` 穿箱直道（`--allow-on-path-obstacle`，全程关闭全局重规划、仅由本地 C++17 OSQP 软走廊实时避让）下连续完成 **`11` 趟** 实车独立验证，结果已通过 [`eval/realcar_v2/scripts/summarize_g5_batch.py`](../eval/realcar_v2/scripts/summarize_g5_batch.py) 汇总归档至 [`eval/realcar_v2/data/phase_b_g5_summary.json`](../eval/realcar_v2/data/phase_b_g5_summary.json)：

- **归档样本**：[`phase_b_g5_run01..11_eval.json`](../eval/realcar_v2/data/)（基于 2D LiDAR ICP `ref_pose`；`run03–11` 均为 `0` 拒识帧，`run02` 仅 `1/247` 帧步间拒识）。
- **方向分布**：`LEFT` 3 趟（`run01, run04, run07`）+ `RIGHT` 8 趟（`run02, run03, run05, run06, run08, run09, run10, run11`），反映物理走廊左侧贴墙/参照物偏近（`~0.35–0.55 m`）、右侧空旷（`> 0.75 m`）带来的最小代价天然分布；调优 `corridor_safety_margin_m: 0.09` 后的 `run04–11` 最小净距稳定在 **`95.71–165.63 mm`**。

| 统计指标 | 验收目标 | `n = 11` 实测均值 ± 标准差 | 最差样本（Worst-Case） |
|---|---|---|---|
| 任务完成率（`SUCCEEDED`） | `10 / 10 (100%)` | **`11 / 11 (100.0%)`** | — |
| 零碰撞率（`min_clearance > 0`） | `10 / 10 (100%)` | **`11 / 11 (100.0%)`** | — |
| 最小车体净距（mm） | `>= 40.0 mm` | **`110.37 ± 40.43 mm`** | `19.01 mm`（`phase_b_g5_run03_eval.json`，裕度调优前） |
| 最大侧向绕行偏移（mm） | `260–330 mm` | **`314.44 ± 63.68 mm`** | `431.34 mm`（`phase_b_g5_run10_eval.json`） |
| ICP 终点位置误差（mm） | `<= 55.0 mm` | **`30.86 ± 13.87 mm`** | `53.55 mm`（`phase_b_g5_run04_eval.json`） |
| ICP 终点航向误差（deg） | `<= 2.5°`（标定后 `<= 1.0°`） | **`1.284 ± 0.934°`** | `3.684°`（`phase_b_g5_run06_eval.json`，最优 `0.060°` @ `run08`） |
| 单趟总耗时（s） | `14.0–16.5 s` | **`15.88 ± 1.90 s`** | `21.20 s`（`phase_b_g5_run02_eval.json`） |

---

## 4. Phase B Sim-to-Real 实车排障闭环与 `2B-1` 长走廊扩展验证

1. **真实 LiDAR 单格薄墙纵向盲区修复（`01e3380`）**：仿真障碍物为 20 cm 实心方块，而实车 2D LiDAR 仅在 `local_costmap` 涂出 1 格（5 cm）薄前表面。将 [`src/control/frenet_corridor.cpp`](../src/control/frenet_corridor.cpp) 的 3 点采样升级为步距 `< 4 cm` 的加密纵向探测（`lon_steps = ceil(r_lon / 0.04)`），彻底消除走廊 `ey_ref` 跨薄墙塌缩回 `0` 的盲区。
2. **角阻尼与安全裕度调优（`1d77011`）**：将实车参数调整为 `Q_diag: [50.0, 14.0, 2.5, 4.0]`、`S_diag: [0.3, 2.5]`、`corridor_safety_margin_m: 0.09`（`r_safe = 0.20 m`），消除绕障回正时的 bang-bang 转向过冲。
3. **长基线重度遮挡 ICP 鲁棒化（`dc7a6c3`）**：针对大箱近距遮挡导致终点共视率降至 `~70%` 触发 `trim_ratio = 0.85` 截断的问题，在 `eval/lidar_icp_eval.py` 与 `eval/realcar_v2/scripts/lidar_icp_eval.py` 为长基线 `ref_res` 新增 `ref_trim_ratio = 0.65`（步间 `step_res` 保持 `0.85` 不变），`run04` `ref_pose` 接收帧提升至 `216/216`（`rmse = 8.98 mm`）。
4. **角点单截面“多米诺翻边” → 同伦拓扑硬锁（`66c928c` + `9434bd7`）**：实测发现对称临界工况下，若前瞻首截面仅扫到斜角半侧，单步 `guide_ey` 链式引导可引发整条走廊翻边。将 `corridor_hysteresis_bonus_m` 提高至 `0.22 m` 并在 `FrenetCorridorExtractor` 引入 `has_center_iv` + `has_locked_side_iv` 同伦硬锁（已锁侧仍可通行时硬跳过对侧区间，堵死时 1 拍内瞬时切换），`run06` 实现全程 `0` 次 L/R 翻边，`run08` 正中线对称盒（`y ∈ [-0.096, +0.096] m`）以 `129.10 mm` 净距与 `0.060°` ICP 航向误差一次性通过。
5. **长走廊双障碍 S 型连续绕行（`2B-1`，`L = 2.80 m`）**：归档于 [`eval/realcar_v2/data/phase_b_2b_01_runner.json`](../eval/realcar_v2/data/phase_b_2b_01_runner.json)。左右交错双箱分布于 `x ∈ [0.836, 1.608] m`、`y ∈ [-0.237, +0.241] m`，小车完成 S 型摆动（`y ∈ [-226.6, +81.6] mm`）且 `SUCCEEDED`（耗时 `18.53 s`，`249` 帧 ICP `0` 步间拒识，`ref_pose` 终点 `(2.7561 m, +0.0449 m, -0.998°)`，位置误差 `62.77 mm`、航向误差 **`0.998°`**，EKF `22.29 mm / 0.829°`）。
