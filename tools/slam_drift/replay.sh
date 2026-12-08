#!/bin/bash
# Offline slam_toolbox replay of a prepped bag in an isolated container (no network, nothing reaches the robot).
# usage: tools/slam_drift/replay.sh NAME PREPPED_BAG SCAN_TOPIC PARAMS_YAML [RATE] [RES]
#   PREPPED_BAG from prep_replay.py (under /data/swarm/drift), PARAMS_YAML a slam_toolbox params file (repo path).
#   Output /data/swarm/drift/out/NAME.{pgm,yaml,json,log}
NAME=$1; BAG=$2; TOPIC=$3; PARAMS=$4; RATE=${5:-1.0}; RES=${6:-0.05}
R=/data/swarm/robot-swarm-brain; W=/data/swarm/drift; mkdir -p $W/out
docker rm -f drift_$NAME >/dev/null 2>&1
exec docker run --rm --name drift_$NAME --network none -e ROS_DOMAIN_ID=77 -v $R:/opt/fleet:ro -v $W:/work -w /work rover-lidar-slam:jazzy bash -c "
source /opt/ros/jazzy/setup.bash
sed -E -e 's#^([[:space:]]+scan_topic:).*#\1 $TOPIC#' -e 's#^([[:space:]]+resolution:[[:space:]]*)[0-9.]+#\1$RES#' -e 's#^([[:space:]]+use_sim_time:).*#\1 true#' /opt/fleet/$PARAMS > /tmp/p.yaml
grep -q use_sim_time /tmp/p.yaml || sed -i 's#ros__parameters:#ros__parameters:\n    use_sim_time: true#' /tmp/p.yaml
ros2 run tf2_ros static_transform_publisher --x 0 --y 0 --z 0.12 --frame-id base_link --child-frame-id lidar_link --ros-args -p use_sim_time:=true >/dev/null 2>&1 &
ros2 launch slam_toolbox online_async_launch.py slam_params_file:=/tmp/p.yaml use_sim_time:=true > /work/out/$NAME.log 2>&1 &
cd /opt/fleet/tools/slam_drift && python3 rec.py /work/out/$NAME.json > /work/out/$NAME.rec.log 2>&1 &
sleep 6
ros2 bag play /work/$BAG --clock 100 -r $RATE --topics /tf $TOPIC >/dev/null 2>&1
sleep 8
ros2 run nav2_map_server map_saver_cli -f /work/out/$NAME --ros-args -p save_map_timeout:=20.0 -p use_sim_time:=true >/dev/null 2>&1
sleep 2; echo done $NAME
"
