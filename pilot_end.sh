#!/bin/bash
# End manual pilot mode: stop rover-pilot (sends zero cmd_vel + session false), restart rover-behaviour (comes up Go off)
docker stop -t 10 rover-pilot >/dev/null; docker rm rover-pilot >/dev/null 2>&1
docker start rover-behaviour >/dev/null
echo "pilot stopped; rover-behaviour restarted (Go off)"
