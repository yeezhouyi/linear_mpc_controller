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

- The global reference is deliberately sent **straight through the physical obstacle** (`--allow-on-path-obstacle`), so the avoidance is 100% local `LinearMpcNav2Controller` corridor QP and no global replanning is involved.
- Two runs on hardware, same `1.20 m` straight reference, obstacle moved between them:

| Run | Obstacle front face | Side chosen | Max lateral detour | Min chassis clearance | ICP endpoint (`ref_pose`) | EKF endpoint | Raw odom yaw drift | Time |
|---|---|---:|---:|---:|---|---:|---:|---:|
| `G5-a` | `0.81 m` | right | `286.9 mm` | **`76.97 mm`** | `46.0 mm / 2.24 deg` | `23.36 mm / 1.356 deg` | `-34.971 deg` | `15.89 s` |
| `G5-b` | `0.69 m` | left | `307.7 mm` | **`55.53 mm`** | `28.7 mm / 2.12 deg` | `20.64 mm / 0.484 deg` | `-0.235 deg` | `14.40 s` |

  Both runs `SUCCEEDED`, both collision-free, clearance positive at every sample. The global straight path is faster than both: `9.61-9.90 s` (Group 1).
- **Methodology correction (this invalidated the first published numbers).** `lidar_icp_eval.py` emits two poses per frame: `seq_pose` (pairwise scan-to-scan accumulation) and `ref_pose` (each scan registered directly against the first scan). Over a `1.2 m` run in a small room the two diverge by up to `9.5 cm` and `7.4 deg`, and the divergence grows monotonically across the run, which is the signature of accumulation drift. **All numbers above use `ref_pose`.** The earlier revision of this section used `seq_pose` and therefore claimed `34.88 mm` clearance and `5.13 deg` heading error; both are artifacts. Two independent checks support `ref_pose`: it agrees with EKF to within `1.5 cm / 1.7 deg` on both runs, and its clearance (`76.97 mm`) lands within `2.5 mm` of the simulator's `79.43 mm`. `eval/realcar_v2/scripts/icp_to_traj.py` now defaults to `ref_pose` and accepts `--pose-key seq_pose` for the legacy behaviour.
- Consequence: the real corridor does **not** use half the simulated margin. It reproduces the simulated margin almost exactly (`77.0 mm` vs `79.4 mm`).
- Heading residual: both runs show an ICP heading error of about `2.1-2.2 deg` while EKF reports `0.5-1.4 deg`, so the estimator is optimistic by roughly `1 deg` and the controller inherits the residual. It is stable across runs, i.e. systematic rather than random.
  - It is not a static gyro bias: with the robot stationary, `/imu` gives median `0.000 rad/s` and mean `+0.0017 rad/s` over 154 samples.
  - Heading is pure gyro integration with no absolute reference: `odom0_config` fuses only `vx` (state index 6) and `imu0_config` fuses only `vyaw` (index 11). The `-34.971 deg` wheel-odometry drift in `G5-a` therefore never reaches EKF yaw; wheel slip affects `vx`, not heading.
  - `slam_toolbox` did not correct it either: `map -> odom` differs from `odom -> base_link` by only `1.0 deg` at the end of the run, so the map frame inherits the odom heading error.
- Effect of moving the obstacle nearer (`G5-b`): the car swung wider (`307.7 mm` vs `286.9 mm`) and kept less clearance (`55.5 mm` vs `77.0 mm`) but tracked the endpoint better and ran faster. Wheel slip collapsed (`-0.235 deg` vs `-34.971 deg` raw odom heading drift), so the gentler geometry did remove the slip that dominated `G5-a`, but it did not remove the `~2 deg` heading residual.
- Artifacts: `plots/fig5_group5_corridor_avoidance.png` (`G5-a`, `ref_pose`), `plots/fig5b_group5_obstacle_069.png` (`G5-b`), `data/phase4_g5_corridor_run.json`, `data/phase4_g5_corridor_eval.json`, `data/phase4_g5_run4_run.json`, `data/phase4_g5_run4_eval.json`.
- Still open: whether the `~2 deg` systematic heading residual is worth attacking, and how. Candidate levers, none tried and no configuration changed: slower pivots (`omega_max`), a longer stationary IMU bias window before motion, or feeding an absolute heading observation into EKF.


> **Operational note (cost us two failed runs).** `controller_server`'s tf2 buffer freezes after roughly `7-8 min` of stack uptime; every `FollowPath` then aborts with `B6B: stale robot pose TF (>49 s)` followed by `Controller patience exceeded`, even though `/tf` and `/odometry/filtered` are still healthy elsewhere. This is the same class of issue as the documented `tf2_ros` ABBA deadlock. **Restart the stack and run within the first two minutes.** Also: killing the stack with `pkill -f '<node patterns>'` leaves the parent `ros2 launch` alive, and the next launch then collides on node names (`No transition matching 1 found for current state cleaningup`) — kill `ros2 launch` too.

### Phase B Addendum: Gyro Calibration, `n = 11` Corridor Repeatability, `2B-1`, & Homotopy-Lock Case Study

- **Gyro Scale Calibration (`k_g = 0.9941`, resolves `~2.1 deg` residual)**:
  - Symmetric CW (`-394.28 deg`) / CCW (`+381.20 deg`) 360-deg spin bag calibration against 2D LiDAR ICP and hardware `header.stamp` IMU integration yielded $k_{g,\text{CW}} = 0.99430$, $k_{g,\text{CCW}} = 0.99399$, combined **$k_g = 0.99415$** (`0.03%` asymmetry).
  - Deploying `gyro_scale_factor = 0.9941` in `ros2/imu_bias_node.cpp` reduced the `1.20 m` obstacle-free straight ICP `ref_pose` endpoint error to **`26.75 mm` / `0.181 deg`** (`8.89 s`, `167` scans, `0` rejected; `12x` lower heading residual than prior `2.12–2.24 deg`; EKF `21.87 mm / 0.220 deg`).
- **Group 5 Corridor Repeatability (`n = 11` independent runs, `LEFT 3` + `RIGHT 8`, all `SUCCEEDED` & collision-free)**:
  - Archived in [`data/phase_b_g5_run01..11_eval.json`](data/) and [`data/phase_b_g5_summary.json`](data/phase_b_g5_summary.json), with representative trajectories [`plots/fig5c_phase_b_g5_left.png`](plots/fig5c_phase_b_g5_left.png) (`run07`, `LEFT`) and [`plots/fig5d_phase_b_g5_centered_lock.png`](plots/fig5d_phase_b_g5_centered_lock.png) (`run08`, dead-center box `y in [-0.096, +0.096] m`, `129.10 mm` clearance, ICP `27.61 mm / 0.060 deg`).

| Metric | Target | `n = 11` Mean +/- Std | Worst-Case |
|---|---:|---:|---|
| Task completion (`SUCCEEDED`) | `10 / 10 (100%)` | **`11 / 11 (100.0%)`** | — |
| Zero collision (`clearance > 0`) | `10 / 10 (100%)` | **`11 / 11 (100.0%)`** | — |
| Min chassis-to-box clearance | `>= 40.0 mm` | **`110.37 +/- 40.43 mm`** | `19.01 mm` (`run03`, pre-margin tuning; `run04–11`: `95.71–165.63 mm`) |
| Max lateral detour | `260–330 mm` | **`314.44 +/- 63.68 mm`** | `431.34 mm` (`run10`) |
| ICP endpoint position err (`ref_pose`) | `<= 55.0 mm` | **`30.86 +/- 13.87 mm`** | `53.55 mm` (`run04`) |
| ICP endpoint yaw err (`ref_pose`) | `<= 2.5 deg` | **`1.284 +/- 0.934 deg`** | `3.684 deg` (`run06`, min `0.060 deg` @ `run08`) |
| Run elapsed time | `14.0–16.5 s` | **`15.88 +/- 1.90 s`** | `21.20 s` (`run02`) |

- **Extended Long Corridor `2B-1` (`L = 2.80 m` Dual-Obstacle S-Bypass)**:
  - Archived in [`data/phase_b_2b_01_runner.json`](data/phase_b_2b_01_runner.json): dual staggered obstacles spanning `x in [0.836, 1.608] m`, `y in [-0.237, +0.241] m`; robot executed smooth S-maneuver (`y in [-226.6, +81.6] mm`) and **`SUCCEEDED`** in `18.53 s` (`249` ICP scans, `0` rejected steps, ICP `ref_pose` endpoint `62.77 mm / 0.998 deg`, EKF `22.29 mm / 0.829 deg`).
- **Real-Car Sim-to-Real Case Study (Domino Flip -> Homotopy Hard Lock & Thin-Wall Fix)**:
  - Beyond simulation, real hardware surfaced three physical edge cases now closed by C++ unit tests: (1) 1-cell (`5 cm`) LiDAR thin-wall longitudinal blind hole solved via `< 4 cm` dense sampling (`src/control/frenet_corridor.cpp`); (2) angular bang-bang overshoot solved by damping & `corridor_safety_margin_m = 0.09`; and (3) corner-cell `guide_ey` domino flip-flop (where a single leading cross-section seeing half an angled box pulls downstream sections across the obstacle) eliminated by raising `corridor_hysteresis_bonus_m` to `0.22 m` and hard-skipping opposite-side candidates (`has_center_iv` + `has_locked_side_iv`), while retaining instant 1-tick release when the committed side is blocked.

## 4. Launch Commands (ROS 2 Humble VM)

```bash
# Controller + EKF + SafetyMux only (FollowPath benchmarks)
ros2 launch linear_mpc_controller leap_realcar_v2.launch.py

# Full Autonomous SLAM + SmacPlannerHybrid + BT Navigator + LinearMpcNav2Controller
ros2 launch linear_mpc_controller leap_realcar_v2_slam_nav2.launch.py
```
