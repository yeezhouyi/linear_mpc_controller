# LEAP_ROS ESP32-S3 V2 Micro-Surgical Firmware Patch (`e8` Baseline)

This directory contains the offline-verified firmware patch pack targeting the exact factory `e8` baseline (`e8e756e25bacb2d010379f36df71586a37492307`) on the Chuyun Tech **LEAP_ROS Basic Edition** ESP32-S3 board.

## What Changes (4 Surgical Fixes + Preserved 300 ms Watchdog)

1. **`main/tasks/control/motion_task.cpp`**: Preserves the verified 300 ms micro-ROS velocity command lease watchdog (`kMicroRosCommandTimeoutTicks = pdMS_TO_TICKS(300)`) while keeping encoder/odom sampling alive after braking.
2. **`main/control/motion_controller.h` / `.cpp`**:
   - Integrates `/odom` directly from raw encoder pulse increments (`dcount_left`, `dcount_right`) via midpoint RK2 (`leap_fw_v2::stepRawPulseOdomRk2`), eliminating the acceleration/deceleration distance loss caused by integrating `0.35`-filtered velocity.
   - Replaces hardcoded `kTrackWidth = 150.0f` with macro-overridable calibrated parameters (`LEAP_WHEEL_DIAMETER_MM = 65.0f`, `LEAP_TRACK_WIDTH_MM = 131.7f`).
   - Replaces the abrupt `±150/255` step jump in `ApplyDeadband` with smooth deadband ramp + velocity feedforward (`leap_fw_v2::computeSmoothWheelPwm`).
3. **`main/tasks/network/microros_task.cpp`**:
   - Removes the unconditional 1 s synchronous blocking `rmw_uros_ping_agent(500, 2)` call inside the main loop; gates health pings via `leap_fw_v2::shouldPingAgent` (only when idle `>= 1500 ms` or `>= 3` publish failures, bounded to `80 ms x 2`).
   - Sets valid diagonal covariances on `/imu` (`angular_velocity_covariance` and `linear_acceleration_covariance`) so `robot_localization` EKF consumes `LSM6DS3` `gyro_z`.
   - Changes invalid `/scan` range fill from `0.0f` to `NAN` (REP-117 / Nav2 compliant).
   - Uses `rmw_qos_profile_sensor_data` (Best Effort) for `/odom`, `/imu`, `/scan`.

## Apply, Build & Safe Flash Workflow (When USB Is Connected)

1. Extract a fresh working copy of the pristine `e8` baseline (never edit `D:\LEAP_Development\original_flash_*` or `e8e756e25...` in place):
   ```bash
   cp -r /mnt/d/LEAP_Development/e8e756e25bacb2d010379f36df71586a37492307/leap_ros_mcu_driver-e8e756e25bacb2d010379f36df71586a37492307 /tmp/leap_e8_v2_build
   cd /tmp/leap_e8_v2_build
   git apply /home/zhouyi/ros2_ws/src/linear_mpc_controller/firmware/leap_e8_v2/leap_e8_v2.patch
   ```
2. Build in the VM's ESP-IDF 5.5.3 environment (`idf.py set-target esp32s3 && idf.py build`).
3. Flash **only the `0x10000` app partition** using your existing `firmware_app_only.py` script (preserving bootloader, partition table, NVS Wi-Fi credentials, and 4 MB rollback image `original_flash_20261002_180809`).
4. Verify with wheels lifted off the floor:
   - 300 ms command timeout stops both wheels cleanly;
   - 5-minute stationary check shows `/odom` steady at ~50 Hz with max inter-packet gap `< 50 ms`;
   - `/imu` has finite positive `angular_velocity_covariance[8]` and `/scan` invalid rays are `NaN`.
