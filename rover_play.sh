#!/bin/bash
# Start the Rover play supervisor (default 2 h) in its own container. Stop early: docker stop rover-play
export TZ=Australia/Melbourne
END=$(( $(date +%s) + ${1:-7200} ))
LOG=/data/swarm/logs/rover-play-$(date +%Y%m%d-%H%M).log
SNAP=play-$(date +%Y%m%d-%H%M)
mkdir -p /data/swarm/robot-swarm-brain/captures/$SNAP
docker rm -f rover-play >/dev/null 2>&1
# whistle "come here" off for the play session (rover_speech.py checks this flag); auto-removed after the session
touch /data/swarm/robot-swarm-brain/config/whistle_off
nohup bash -c "sleep $(( ${1:-7200} + 60 )); rm -f /data/swarm/robot-swarm-brain/config/whistle_off" >/dev/null 2>&1 < /dev/null &
docker run -d --name rover-play --network host -e TZ=Australia/Melbourne -e ROS_DOMAIN_ID=0 \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/opt/fleet/fastdds_udp.xml -e PLAY_END=$END -e SNAP_DIR=/captures/$SNAP \
  -v /data/swarm/robot-swarm-brain:/opt/fleet:ro -v /data/swarm/logs:/logs \
  -v /data/swarm/robot-swarm-brain/captures:/captures \
  ros:jazzy-ros-base bash -c "source /opt/ros/jazzy/setup.bash && exec python3 -u /opt/fleet/rover_play.py" >/dev/null
ln -sf "$LOG" /data/swarm/logs/rover-play-latest.log
nohup docker logs -f rover-play > "$LOG" 2>&1 < /dev/null &
echo "started, ends $(date -d @$END '+%H:%M %Z'), log $LOG, snaps captures/$SNAP"
