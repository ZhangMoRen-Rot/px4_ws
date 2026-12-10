#!/bin/bash
# 录飞行数据。用法: rec [额外话题...]
# Ctrl+C 停止录制。
set -e

OUT="$HOME/px4_ws/bags/$(date +%m%d_%H%M)"
mkdir -p "$HOME/px4_ws/bags"
echo "输出目录: $OUT"

exec ros2 bag record -o "$OUT" \
  --qos-profile-overrides-path "$HOME/px4_ws/tools/qos_overrides.yaml" \
  /aruco/pose \
  /fmu/out/vehicle_odometry \
  /fmu/out/vehicle_status \
  /fmu/out/vehicle_attitude \
  /fmu/out/vehicle_local_position \
  /fmu/in/trajectory_setpoint \
  /fmu/in/offboard_control_mode \
  /tf /tf_static \
  /rosout \
  /clock \
  /gazebo/model_states \
  "$@"
