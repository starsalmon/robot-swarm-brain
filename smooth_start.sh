#!/bin/bash
# Smooth continuous drive mode (rover_smooth_drive.py): stop rover-behaviour/rover-pilot (both publish /cmd_vel), start rover-smooth.
# Steer by writing /data/swarm/logs/smooth/goal.json. Undo: smooth_end.sh
cd /data/swarm/robot-swarm-brain
mkdir -p /data/swarm/logs/smooth
echo '{"mode":"stop"}' > /data/swarm/logs/smooth/goal.json
docker stop rover-behaviour >/dev/null 2>&1; docker rm -f rover-pilot rover-smooth >/dev/null 2>&1
docker run -d --name rover-smooth --network host -e TZ=Australia/Melbourne -e ROS_DOMAIN_ID=0 -e W_MAX=${W_MAX:-0.015} -e W_SLEW=${W_SLEW:-0.04} -e V_MIN=${V_MIN:-0.07} -e CRUISE=${CRUISE:-0.25} -e TURN_ON_DEG=${TURN_ON_DEG:-135} -e TURN_AGAIN_DEG=${TURN_AGAIN_DEG:-160} -e KEEPOUT_FILE=${KEEPOUT_FILE:-} \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/opt/fleet/fastdds_udp.xml \
  -v /data/swarm/robot-swarm-brain:/opt/fleet:ro -v /data/swarm/logs:/logs \
  ros:jazzy-ros-base bash -c "source /opt/ros/jazzy/setup.bash && exec python3 -u /opt/fleet/rover_smooth_drive.py" >/dev/null
echo "rover-smooth started (goal=stop); rover-behaviour stopped"
