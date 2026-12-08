#!/bin/bash
# Run a slam_drift script in an isolated container (no network: nothing reaches the live ROS graph or the robot).
# usage: tools/slam_drift/run.sh SCRIPT.py ARGS...   (bags under /logs/bags, outputs under /work)
R=/data/swarm/robot-swarm-brain; W=/data/swarm/drift; mkdir -p $W
exec docker run --rm --network none -e ROS_DOMAIN_ID=77 -v $R:/opt/fleet:ro -v /data/swarm/logs:/logs:ro -v $W:/work -w /work \
  rover-lidar-slam:jazzy bash -c "source /opt/ros/jazzy/setup.bash; python3 /opt/fleet/tools/slam_drift/$*"
