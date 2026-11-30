#!/bin/bash
echo "container: $(docker inspect -f '{{.State.Status}}' rover-play 2>/dev/null || echo absent)"
cat /data/swarm/logs/rover-play-status.json 2>/dev/null; echo
tail -n 10 /data/swarm/logs/rover-play-latest.log
