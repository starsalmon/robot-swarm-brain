#!/bin/bash
# Hard safety net: if the supervisor dies or overruns, e-stop Rover.
set -u
RUN=/data/swarm/robot-swarm-brain/maps/lidar/house_run
LOG=$RUN/watchdog.log
HB=$RUN/supervisor.heartbeat
SLAM=rover-lidar-slam
MAX_S=${HOUSE_WATCHDOG_S:-900}  # 15 minutes
STALE_S=90
mkdir -p "$RUN"
echo "$(date -Is) watchdog start max=${MAX_S}s" | tee -a "$LOG"
t0=$(date +%s)

estop() {
  reason=$1
  echo "$(date -Is) WATCHDOG ESTOP: $reason" | tee -a "$LOG"
  docker exec "$SLAM" bash -lc 'source /opt/ros/jazzy/setup.bash && ros2 topic pub --once /rover/button_event std_msgs/msg/UInt8 "{data: 3}"' >>"$LOG" 2>&1 || true
}

while true; do
  now=$(date +%s)
  elapsed=$((now - t0))
  if [ "$elapsed" -ge "$MAX_S" ]; then
    estop "hard deadline ${MAX_S}s"
    exit 0
  fi
  if [ -f "$RUN/supervisor.done" ]; then
    echo "$(date -Is) supervisor.done seen, watchdog exit" | tee -a "$LOG"
    exit 0
  fi
  if [ -f "$HB" ]; then
    hb=$(cut -d. -f1 < "$HB" 2>/dev/null || echo 0)
    # Ignore a leftover heartbeat from a previous supervisor (older than this watchdog).
    if [ "$hb" -lt "$t0" ]; then
      if [ "$elapsed" -gt 60 ]; then
        estop "no fresh supervisor heartbeat after 60s"
        exit 1
      fi
    else
      age=$((now - hb))
      if [ "$age" -gt "$STALE_S" ]; then
        estop "supervisor heartbeat stale ${age}s"
        exit 1
      fi
    fi
  else
    # allow 60s for first heartbeat
    if [ "$elapsed" -gt 60 ]; then
      estop "no supervisor heartbeat after 60s"
      exit 1
    fi
  fi
  sleep 2
done
