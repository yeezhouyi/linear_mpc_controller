# LEAP_ROS Real-Car V2 Closed-Loop Control & SLAM/Nav2 Validation Report

- **Branch**: `v2/realcar-nav2`
- **Hardware**: LEAP_ROS Differential-Drive Robot (ESP32-S3, AT8236 dual H-bridge, Hall-encoder TT motors, LSM6DS3 6-DoF IMU, 360 deg 2D LiDAR, rear swivel caster) over 2.4 GHz Wi-Fi UDP micro-ROS (`192.168.0.157` <-> VMware Ubuntu 22.04 / ROS 2 Humble CycloneDDS `192.168.0.179`).
- **Ground-Truth Metrology**: 2D LiDAR Point-to-Line ICP (`scripts/lidar_icp_eval.py`, `0` rejected frames across all Phase 4 runs) cross-checked against physical floor ruler measurements.

## 1. Firmware V2.1 & Physical System Identification

- **Firmware Patch** (`firmware/leap_e8_v2/leap_e8_v2.patch`):
  - Enforced REP-103 forward `+x` / CCW `+z` chassis convention (`LEAP_CHASSIS_FLIP_180 = 1`) in kinematics & RK2 odometry without altering factory inner wheel PID loops.
  - Upgraded telemetry cadence to steady `50.02 Hz` `/odom` (eliminating `432 ms` stalls), `50.03 Hz` `/imu` with physical covariances (`gyro_cov[8] = 2.5e-4`), and `10.02 Hz` `/scan` with IEEE-754 `NaN` invalid rays (`0` zero-range artifacts).
  - Added bidirectional-gated `2.5 s` idle micro-ROS reconnect (`1.64 s` verified recovery without reboot).
- **System ID Calibration**:
  - **1.00 m straight**: 2D ICP `1.00746 m` vs physical ruler `~100.75 cm` -> locked `LEAP_WHEEL_DIAMETER_MM = 65.14f`; longitudinal `delay ≈ 25 ms, tau ≈ 25 ms`, velocity RMSE `0.0072 m/s`.
  - **+-360 deg spin**: loop closure `+0.296 deg` (`4.15 mm`) -> locked `LEAP_TRACK_WIDTH_MM = 127.81f` (`0.26%` CCW/CW symmetry vs factory `150.0 mm`); angular `delay ≈ 55 ms, tau ≈ 30 ms`.

## 2. Control & State Estimation Architecture

- **State Estimation**: `imu_bias_node` (>=80 startup samples) -> `ekf_filter_node` (`robot_localization`, 50 Hz fusing wheel `vx` + calibrated IMU `vyaw` with `smooth_lagged_data: true`, `transform_time_offset: 0.06`) -> optional `slam_toolbox` (`CeresSolver`, `map -> odom` scan-matching & loop closure).
- **Navigation & Control**: `SmacPlannerHybrid` (Dubins `R_min = 0.28 m`) + `bt_navigator` (`navigate_w_replanning_only_if_goal_is_updated.xml`) + `LinearMpcNav2Controller` (C++17 / Eigen / OSQP `N = 20, Ts = 0.05 s`) with `DelayPredictor`, 1-DoF `YawDob`, and two-stage `TerminalDocking` (`kApproach` + `kAlignYaw`), guarded by `safety_mux_node`.
- **Verification**: `20/20` CTest passing (`0.57 s`) and `v2_ablation_sim` passing all V2 gates.

## 3. Real-Car Validation Summary

### Group 1: 1.20 m Straight Closed-Loop (EKF-only vs EKF + `slam_toolbox`)

| Configuration | Nav2 Status / Time | 2D LiDAR ICP Endpoint | ICP Endpoint Error | ICP Lateral RMS / Max | Raw Wheel `/odom` Yaw |
|---|---:|---|---:|---:|---:|
| EKF-only (`t1`) | `SUCCEEDED` / `9.90 s` | `(1.2127 m, +57.39 mm, +2.516 deg)` | `58.78 mm` | `36.68 / 58.35 mm` | `+7.390 deg` |
| **EKF + `slam_toolbox` (`v2`)** | **`SUCCEEDED` / `9.61 s`** | **`(1.2048 m, +7.00 mm, -0.067 deg)`** | **`8.49 mm` (6.9x)** | **`8.18 / 15.61 mm` (4.5x)** | `+4.097 deg` |

### Group 2: Curve Tracking (C1 S-Curve & Smooth 90-deg Arc)

| Trajectory | Nav2 Status / Time | ICP Endpoint `(x, y, yaw)` | ICP Moving Cross-Track RMS | EKF Cross-Track RMS | Mid-Cruise Smoothness |
|---|---:|---|---:|---:|---|
| S-Curve (`L=1.10 m, W=0.34 m`) | `SUCCEEDED` / `11.11 s` | `(1.1115 m, -0.3127 m, -0.452 deg)` | `20.62 mm` | `2.36 mm` | Continuous (`peak v=0.179 m/s`) |
| 90-deg Arc (`R=0.45 m, t2`) | `SUCCEEDED` / `6.86 s` | `(0.4080 m, -0.4848 m, -89.931 deg)` | `27.73 mm` | `0.63 mm` | `v_mean=0.161 m/s, w_mean=-0.349 rad/s` |

### Group 3: `slam_toolbox` Online Mapping + Native Nav2 3-Waypoint Autonomous Patrol
- **Total Planned Loop**: `4.638 m` across 3 waypoints (`WP1 -> WP2 -> WP3`, including two 180-deg Dubins U-turns), **`all_succeeded: true`** in **`44.63 s`**.
- **Saved Map**: `maps/leap_room_map.pgm/.yaml` (`156 x 71 @ 0.05 m/pix`).
- **Loop-Closure Consistency (`505/505` ICP steps, 0 rejected)**: Raw `/odom` drifted `+154.8 mm / +9.800 deg` (`+15.857 deg` peak at WP2), EKF drifted `+41.8 mm / +2.437 deg`, while `slam_toolbox` agreed with 2D LiDAR ICP ground truth within **`26.18 mm` / `0.259 deg`**.

### Group 4: Controlled Real-Car 4-Tier Ablation (`A0` -> `A3` on C1 S-Curve `L=1.05 m, W=0.28 m`)

| Tier | Modules Enabled | Nav2 Status / Time | ICP Endpoint Error | ICP Heading Error | ICP Cross-Track RMS | EKF Endpoint Error / RMSE |
|---|---|---:|---:|---:|---:|---:|
| `A0` | Pure MPC Baseline (`sign=+1`) | `ABORTED` (`4.29 s`) | `909.76 mm` | `13.71 deg` | `9.20 mm` *(first 2.6 s)* | `914.46 mm` / `2.65 mm` |
| `A1` | `+DelayPredictor` (`sign=-1`) | `TIMEOUT` (`19.20 s`) | `148.02 mm` | `10.34 deg` | **`4.99 mm`** | `159.04 mm` / `13.76 mm` |
| `A2` | `+Delay + TerminalDocking` | `SUCCEEDED` (`10.28 s`) | `25.05 mm` | **`0.015 deg`** | `11.17 mm` | `9.23 mm` / `6.48 mm` |
| **`A3`** | **Full V2 (`+Delay + Yaw DOB + Docking`)** | **`SUCCEEDED` (`9.94 s`)** | **`10.87 mm` (83.7x vs A0)** | `0.942 deg` | `13.81 mm` | **`7.46 mm` / `3.24 mm`** |

### Group 5: Real-Car On-Path Box Bypass (C++17 OSQP Soft Corridor, `L=1.20 m`, box on the path centreline)

- The global reference is deliberately sent **straight through the physical box** (`--allow-on-path-obstacle`), so avoidance is 100% local `LinearMpcNav2Controller` corridor QP and the global planner is out of the loop.
- Box envelope auto-calibrated from the first `/scan` cluster: `x=[0.8105, 0.8284] m`, `y=[-0.0871, +0.0996] m` (14 LiDAR points) -> `17.1 cm` wide, centred on the path.
- `local_costmap` marks the box as a lethal bar (`100` published, 1 cell deep in `x`, 5 cells wide in `y` at `0.05 m/pix`); the controller reported `FollowPath configured: Ts=0.100 cmd_dt=0.050 N=25 v_max=0.22 omega_max=1.00 corridor=1`.
- **Result**: `SUCCEEDED` in **`15.89 s`**; 2D LiDAR ICP ground truth (**`232/232` accepted steps, 0 rejected**) shows a **`233.1 mm`** maximum lateral detour, and a **minimum chassis-to-box clearance of `+34.88 mm`** — positive at every sample, i.e. no contact. ICP endpoint `(1.1984 m, 0.0516 m, 5.132 deg)`; EKF endpoint error **`23.36 mm / 1.356 deg`**.
- Baseline comparison: the same `1.20 m` straight path with no obstacle completes in `9.61-9.90 s` (Group 1), so the bypass cost **+61%** travel time from the extra lateral arc and return.
- Sim vs real: the simulator reports `79.43 mm` clearance for the same scenario; the real car achieved `34.88 mm`, i.e. the real corridor uses roughly half the simulated margin. Still collision-free, but this is the tightest Group 5 number so far.
- Artifacts: `plots/fig5_group5_corridor_avoidance.png`, `data/phase4_g5_corridor_run.json`, `data/phase4_g5_corridor_eval.json`.
- **Open issue — heading deviation and a 5 cm lateral endpoint offset.** Confirmed by the operator on video and by the data:
  - `ekf_rel_body` ends at `(1.1771 m, -0.0044 m, -1.356 deg)` while ICP ground truth ends at `(1.1984 m, +0.0516 m, +5.132 deg)`. The two **disagree in sign**, so the true heading discrepancy is `5.132 - (-1.356) = 6.49 deg`, not `3.8 deg` (an earlier revision of this section subtracted the magnitudes and dropped the sign). The operator's video confirms the chassis stops visibly yawed left, i.e. **the ICP sign is the physically real one and EKF believed it was already centred** — so the controller stopped on a pose the estimator got wrong, rather than the estimator disagreeing with a correct stop.
  - `raw_odom_rel_body` reports a `-34.971 deg` wheel-odometry heading drift over the same 1.20 m. **This does not enter EKF yaw**: `odom0_config` fuses only `vx` (state index 6) and `imu0_config` fuses only `vyaw` (index 11), so heading is pure gyro integration with no absolute reference. The residual therefore sits in the IMU path (bias `+0.0023 rad/s` measured at start = `0.13 deg/s` -> `2.1 deg` over 16 s, plus scale error), not in wheel slip. Wheel slip matters for `vx`, not for heading.
  - Used-up return distance: the book stack's rear edge sits at about `x = 1.02 m` (confirmed by the `0.158 m` rear LiDAR return after the run) while the goal is `L = 1.20 m`, leaving only about `15 cm` to null a `23.3 cm` lateral offset plus the yaw. The trajectory hook at `x ~ 1.17 m` is the car being asked to straighten in that final stretch.
  - Not yet isolated: whether the dominant term is EKF heading residual or the short return distance. Cheapest discriminating test is to raise `L` from `1.20 m` to `1.50 m` with the box unchanged: if the last 45 cm runs straight but the body still arrives yawed 4-6 deg, the estimator is the cause; if the hook disappears entirely, the short return distance was the cause.

> **Operational note (cost us two failed runs).** `controller_server`'s tf2 buffer freezes after roughly `7-8 min` of stack uptime; every `FollowPath` then aborts with `B6B: stale robot pose TF (>49 s)` followed by `Controller patience exceeded`, even though `/tf` and `/odometry/filtered` are still healthy elsewhere. This is the same class of issue as the documented `tf2_ros` ABBA deadlock. **Restart the stack and run within the first two minutes.** Also: killing the stack with `pkill -f '<node patterns>'` leaves the parent `ros2 launch` alive, and the next launch then collides on node names (`No transition matching 1 found for current state cleaningup`) — kill `ros2 launch` too.

## 4. Launch Commands (ROS 2 Humble VM)

```bash
# Controller + EKF + SafetyMux only (FollowPath benchmarks)
ros2 launch linear_mpc_controller leap_realcar_v2.launch.py

# Full Autonomous SLAM + SmacPlannerHybrid + BT Navigator + LinearMpcNav2Controller
ros2 launch linear_mpc_controller leap_realcar_v2_slam_nav2.launch.py
```
