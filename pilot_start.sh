#!/bin/bash
# Manual pilot mode: stop rover-behaviour (its idle zero /cmd_vel would fight), start rover-pilot. Undo: pilot_end.sh
cd /data/swarm/robot-swarm-brain
mkdir -p /data/swarm/logs/pilot
docker stop rover-behaviour >/dev/null
docker rm -f rover-pilot >/dev/null 2>&1
docker run -d --name rover-pilot --network host -e TZ=Australia/Melbourne -e ROS_DOMAIN_ID=0 \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/opt/fleet/fastdds_udp.xml \
  -v /data/swarm/robot-swarm-brain:/opt/fleet:ro -v /data/swarm/logs:/logs \
  ros:jazzy-ros-base bash -c "source /opt/ros/jazzy/setup.bash && exec python3 -u /opt/fleet/rover_pilot.py" >/dev/null
echo "pilot started; rover-behaviour stopped"
