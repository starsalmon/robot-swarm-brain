#!/bin/bash
# (Re)start the local vision container: Ollama VLM labels for the local explorer. Idle unless Rover is exploring.
# Needs the ollama container (docker run -d --name ollama --gpus all --network host -e OLLAMA_HOST=127.0.0.1:11434 ...).
docker rm -f rover-vision >/dev/null 2>&1
docker run -d --name rover-vision --restart unless-stopped --network host -e TZ=Australia/Melbourne -e ROS_DOMAIN_ID=0 \
  -e FASTRTPS_DEFAULT_PROFILES_FILE=/opt/fleet/fastdds_udp.xml -e VISION_MODEL=${VISION_MODEL:-gemma3:4b} \
  -v /data/swarm/robot-swarm-brain:/opt/fleet:ro -v /data/swarm/logs:/logs -v /data/swarm/robot-swarm-brain/captures:/captures \
  ros:jazzy-ros-base bash -c "source /opt/ros/jazzy/setup.bash && exec python3 -u /opt/fleet/rover_vision.py" >/dev/null
echo "rover-vision started (${VISION_MODEL:-gemma3:4b})"
