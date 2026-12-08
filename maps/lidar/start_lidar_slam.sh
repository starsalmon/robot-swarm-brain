#!/usr/bin/env bash
# Start STL-19P mapping on the NUC. Does not publish cmd_vel or touch /fleet/allow_drive.
# TF: base_link -> lidar_link
#   xyz: 0.00, 0.00, 0.12 m  (z is an unmeasured placeholder near camera-deck height)
#   rpy_deg: 0, 0, 0
#   2026-11-20: lidar remounted, triangle (scan 0 rad / +X) faces forward (base_link +X). Box test: box 0.28 m dead ahead at scan 0 deg -> yaw 0.
#   Before 2026-11-20 (old mount, yaw -90): triangle pointed starboard (base_link -Y).
#   Confirmed 2026-11-12 from live /rover/scan vs ToF: angle 0 matches /rover/tof/right (~0.82 vs 0.86 m);
#   +90 deg CCW matches /rover/tof/front (sector min ~1.24 vs 1.33 m).
# Scans are restamped onto the brain clock as /rover/scan_sync because the Pro S3
# uses its own uptime clock, which does not line up with odom->base_link.
set -eo pipefail
source /opt/ros/jazzy/setup.bash
ros2 run tf2_ros static_transform_publisher \
  --x 0 --y 0 --z 0.12 \
  --roll 0 --pitch 0 --yaw 0.0 \
  --frame-id base_link --child-frame-id lidar_link &
python3 /maps/lidar/scan_stamp.py &
# Map grid resolution: SLAM_RESOLUTION env, else maps/lidar/slam_resolution.txt, else the 0.05 m in the params file.
# e.g. 0.025 for a finer grid. The params file itself is not edited; a copy with the resolution replaced is used.
RES=${SLAM_RESOLUTION:-$(cat /maps/lidar/slam_resolution.txt 2>/dev/null | tr -d ' \n')}
PARAMS=/maps/lidar/mapper_params_online_async.yaml
if [ -n "$RES" ] && [ "$RES" != 0.05 ]; then
  PARAMS=/tmp/mapper_params_res.yaml
  sed -E "s/^([[:space:]]+resolution:[[:space:]]*)[0-9.]+/\1$RES/" /maps/lidar/mapper_params_online_async.yaml > $PARAMS
  echo "slam map resolution: $RES m"
fi
exec ros2 launch slam_toolbox online_async_launch.py \
  slam_params_file:=$PARAMS \
  use_sim_time:=false
