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

---

## 3. Group 5 实车重复性统计验收协议（`n = 10` 模板）

为将 Group 5 局部软走廊绕障从 `n = 2` 验证升级为统计学可信的交付基线，后续上车补测按以下固定工况连续执行 **10 趟**（左绕 5 趟 + 右绕 5 趟）并填入下表：

- **固定工况**：全局直道 `L = 1.20 m`，路径中心放置 `17–20 cm` 实体障碍箱（前缘位于 `x ≈ 0.70–0.80 m`），开启 `--allow-on-path-obstacle` 关闭全局重规划。
- **统计口径**：全部位姿与净距基于 2D LiDAR Point-to-Line ICP `ref_pose`（0 拒识帧）计算。

| 统计指标 | 验收目标 | `n = 10` 实测均值 ± 标准差 | 最差样本（Worst-Case） |
|---|---|---|---|
| 任务完成率（`SUCCEEDED`） | `10 / 10 (100%)` | — | — |
| 零碰撞率（`min_clearance > 0`） | `10 / 10 (100%)` | — | — |
| 最小车体净距（mm） | `>= 40.0 mm` | — | — |
| 最大侧向绕行偏移（mm） | `260–330 mm` | — | — |
| ICP 终点位置误差（mm） | `<= 55.0 mm` | — | — |
| ICP 终点航向误差（deg） | `<= 2.5°`（标定后 `<= 1.0°`） | — | — |
| 单趟总耗时（s） | `14.0–16.5 s` | — | — |
