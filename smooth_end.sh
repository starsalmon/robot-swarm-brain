#!/bin/bash
# End smooth drive mode: stop rover-smooth, restart rover-behaviour.
echo '{"mode":"stop"}' > /data/swarm/logs/smooth/goal.json; sleep 1
docker rm -f rover-smooth >/dev/null 2>&1; docker stop -t 5 rover-bag >/dev/null 2>&1; docker rm -f rover-bag rover-guard >/dev/null 2>&1; kill $(cat /data/swarm/logs/smooth/autosave.pid 2>/dev/null) 2>/dev/null; pkill -f "ping -D -i 0.2 192.168.3.(71|241|130)" 2>/dev/null; docker exec rover-lidar-slam pkill -f wifimon.py 2>/dev/null; docker exec rover-lidar-slam pkill -f "while true; do timeout 15 python3 /maps/lidar/render_map_png.py" 2>/dev/null; docker start rover-behaviour >/dev/null; docker start rover-camera >/dev/null 2>&1
# Per-board link log from the run (see smooth_map_run.sh).
LN=$(cat /data/swarm/logs/smooth/linklog.name 2>/dev/null); docker exec rover-lidar-slam pkill -f "python3 /tmp/linklog[.]py" 2>/dev/null
[ -n "$LN" ] && docker cp rover-lidar-slam:/tmp/linklog.jsonl /data/swarm/logs/smooth/linklog_$LN.jsonl 2>/dev/null && echo "link log: /data/swarm/logs/smooth/linklog_$LN.jsonl"
echo "rover-smooth stopped; rover-behaviour started"
