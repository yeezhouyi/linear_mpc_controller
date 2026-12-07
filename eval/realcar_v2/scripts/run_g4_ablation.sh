#!/usr/bin/env bash
set -eo pipefail
source /opt/ros/humble/setup.bash
source /home/yee/leap_v2_ws/install/setup.bash
export RMW_IMPLEMENTATION=rmw_cyclonedds_cpp

SIGN_VAL="${SIGN_VAL:--1}"

set_tier() {
  local delay="$1"
  local dob="$2"
  local dock="$3"
  ros2 lifecycle set /controller_server deactivate >/dev/null
  ros2 lifecycle set /controller_server cleanup >/dev/null
  ros2 param set /controller_server FollowPath.enable_delay_compensation "$delay" >/dev/null
  ros2 param set /controller_server FollowPath.enable_yaw_dob "$dob" >/dev/null
  ros2 param set /controller_server FollowPath.enable_terminal_docking "$dock" >/dev/null
  ros2 lifecycle set /controller_server configure >/dev/null
  ros2 lifecycle set /controller_server activate >/dev/null
  echo "PARAMS: delay=$(ros2 param get /controller_server FollowPath.enable_delay_compensation) dob=$(ros2 param get /controller_server FollowPath.enable_yaw_dob) dock=$(ros2 param get /controller_server FollowPath.enable_terminal_docking)"
}

reposition_start() {
  local tag="$1"
  set_tier true true true
  local chosen=""
  for cand in \
    "0.10,0.40,-80.0;0.05,-0.45,100.0" \
    "0.05,0.25,-80.0;0.05,-0.45,100.0" \
    "-0.10,0.25,-80.0;0.05,-0.45,100.0" \
    "0.05,-0.45,100.0"; do
    if python3 /home/yee/leap_v2_diag/nav2_slam_mission_runner.py --absolute --goals "$cand" --plan-only >/dev/null 2>&1; then
      chosen="$cand"
      break
    fi
  done
  if [ -z "$chosen" ]; then
    echo "ERROR: No valid reposition plan after $tag" >&2
    exit 3
  fi
  echo "=== REPOSITION AFTER $tag via $chosen ==="
  python3 /home/yee/leap_v2_diag/nav2_slam_mission_runner.py \
    --absolute --goals "$chosen" --timeout 30.0 \
    --out "/home/yee/leap_v2_diag/phase4_g4_repo_${tag}.json"
}

run_one_tier() {
  local tier="$1"
  local delay="$2"
  local dob="$3"
  local dock="$4"
  local do_repo="$5"

  echo "========================================"
  echo "=== TIER $tier (delay=$delay dob=$dob dock=$dock sign=$SIGN_VAL) ==="
  set_tier "$delay" "$dob" "$dock"

  local bag_dir="/home/yee/leap_v2_diag/phase4_g4_${tier}"
  rm -rf "$bag_dir"
  ros2 bag record -o "$bag_dir" \
    --qos-profile-overrides-path /home/yee/leap_v2_diag/qos_v2_bag.yaml \
    /odom /imu /imu/calibrated /odometry/filtered /scan /cmd_vel_nav /cmd_vel /tf /tf_static /local_costmap/published_footprint \
    > "/tmp/p4_g4_${tier}_bag.log" 2>&1 < /dev/null &
  local bag_pid=$!

  sleep 1.6
  python3 /home/yee/leap_v2_diag/nav2_follow_path_runner.py \
    --mode scurve --length 1.05 --width 0.28 --sign "$SIGN_VAL" --min-clearance 0.28 --timeout 18.0 \
    --out "/home/yee/leap_v2_diag/phase4_g4_${tier}.json" || true

  sleep 0.8
  kill -SIGINT "$bag_pid" 2>/dev/null || true
  wait "$bag_pid" 2>/dev/null || true
  sleep 0.5

  if [ "$do_repo" = "1" ]; then
    reposition_start "$tier"
  fi
}

for spec in "$@"; do
  IFS=: read -r tier delay dob dock do_repo <<< "$spec"
  run_one_tier "$tier" "$delay" "$dob" "$dock" "$do_repo"
done
