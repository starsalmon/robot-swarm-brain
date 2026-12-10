#!/bin/bash
# Pause Rover motion when T-Display (.71) micro-ROS session drops; resume when no
# close has been seen for STABLE_S seconds. Does not write /fleet/allow_drive.
# Does not estop. Does not pause until the explore Go session is actually on.
set -u
export TZ=Australia/Melbourne
H=/data/swarm/robot-swarm-brain/maps/lidar/house_run
LOG=$H/flap_guard.log
STOP=$H/flap_guard.stop
STABLE_S=${STABLE_S:-8}
say(){ echo "$(date '+%H:%M:%S') $*" | tee -a "$LOG"; }
zero_cmd(){
  docker exec rover-lidar-slam bash -lc 'source /opt/ros/jazzy/setup.bash && python3 - <<"PY"
import rclpy
from geometry_msgs.msg import Twist
from rclpy.qos import QoSProfile, ReliabilityPolicy, DurabilityPolicy, HistoryPolicy
rclpy.init()
n=rclpy.create_node("flap_guard_zero")
qos=QoSProfile(depth=10, reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.VOLATILE, history=HistoryPolicy.KEEP_LAST)
p=n.create_publisher(Twist, "/cmd_vel", qos)
msg=Twist()
for _ in range(8):
    p.publish(msg)
    rclpy.spin_once(n, timeout_sec=0.05)
n.destroy_node(); rclpy.shutdown()
PY' >/dev/null 2>&1 || true
}
beh_paused=0
pause_beh(){
  if [ "$beh_paused" = 0 ]; then
    zero_cmd
    docker pause rover-behaviour >/dev/null 2>&1 && { beh_paused=1; say "PAUSED rover-behaviour (T-Display session dropped)"; } || say "WARN: docker pause rover-behaviour failed"
    zero_cmd
  fi
}
resume_beh(){
  if [ "$beh_paused" = 1 ]; then
    docker unpause rover-behaviour >/dev/null 2>&1 && { beh_paused=0; say "RESUMED rover-behaviour (no .71 close for ${STABLE_S}s)"; } || say "WARN: docker unpause failed"
  fi
}
go_on(){
  python3 - <<'P' 2>/dev/null
import json,os,sys
p="/data/swarm/robot-swarm-brain/maps/lidar/house_run/live.json"
if not os.path.exists(p):
    sys.exit(1)
d=json.load(open(p))
sys.exit(0 if d.get("go") is True else 1)
P
}
say "flap_guard up pid $$ STABLE_S=$STABLE_S (pauses only after Go)"
while [ ! -f "$STOP" ] && [ ! -f "$H/babysit.quit" ]; do
  if [ -f "$H/babysit.state" ]; then
    st=$(cat "$H/babysit.state" 2>/dev/null || true)
    case "$st" in
      HALT_*|QUIT|DONE) say "babysit.state=$st — exiting"; resume_beh; exit 0;;
    esac
  fi
  logs=$(docker logs --since ${STABLE_S}s microros-agent 2>&1 || true)
  closed=$(echo "$logs" | grep '192.168.3.71' | grep -c 'session closed' || true)
  if go_on; then
    if [ "${closed:-0}" -gt 0 ]; then
      pause_beh
    else
      resume_beh
    fi
  else
    # never hold behaviour during preflight / before Go
    resume_beh
  fi
  sleep 1
done
resume_beh
say "flap_guard exit"
