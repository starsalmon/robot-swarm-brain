#!/bin/bash
# explore_mode.sh [local|classic]  -- show or set Rover's EXPLORE planner (rover_behaviour picks it up within 1 s).
# local = rover_local_explore (default), classic = old rover_explore L8/VL53 explorer.
F=/data/swarm/robot-swarm-brain/config/explore_mode
if [ -n "$1" ]; then echo "$1" > "$F"; fi
echo "explore mode file: $(cat $F 2>/dev/null || echo 'unset (default local)')"
