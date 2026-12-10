#!/bin/bash
set -euo pipefail
HOST_MAP=/data/swarm/robot-swarm-brain/maps/lidar
SRC_DIR=$(cd "$(dirname "$0")" && pwd)
mkdir -p "$HOST_MAP/house_run"
copy_ok() {
  src=$1; dst=$2
  if [ "$src" -ef "$dst" ]; then
    return 0
  fi
  copy_ok "$src" "$dst"
}
copy_ok "$SRC_DIR/house_status_node.py" "$HOST_MAP/house_status_node.py"
copy_ok "$SRC_DIR/render_map_png.py" "$HOST_MAP/render_map_png.py"
copy_ok "$SRC_DIR/house_supervisor.py" "$HOST_MAP/house_run/house_supervisor.py"
copy_ok "$SRC_DIR/lidar_watch.py" "$HOST_MAP/house_run/lidar_watch.py"
copy_ok "$SRC_DIR/pub_cmd.py" "$HOST_MAP/house_run/pub_cmd.py"
copy_ok "$SRC_DIR/watchdog.sh" "$HOST_MAP/house_run/watchdog.sh"
chmod +x "$HOST_MAP/house_run/"*.py "$HOST_MAP/house_run/watchdog.sh" || true
rm -f "$HOST_MAP/house_run/supervisor.done" "$HOST_MAP/house_run/stop.flag"
# start watchdog first (hard 15 min e-stop)
nohup bash "$HOST_MAP/house_run/watchdog.sh" >"$HOST_MAP/house_run/watchdog.nohup" 2>&1 &
echo $! > "$HOST_MAP/house_run/watchdog.pid"
# run supervisor in foreground of this script's nohup if requested
export HOUSE_DURATION_S=${HOUSE_DURATION_S:-720}
export HOUSE_SNAPSHOT_EVERY_S=${HOUSE_SNAPSHOT_EVERY_S:-180}
python3 "$HOST_MAP/house_run/house_supervisor.py"
rc=$?
date +%s > "$HOST_MAP/house_run/supervisor.done"
exit $rc
