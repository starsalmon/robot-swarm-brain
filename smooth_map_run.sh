#!/bin/bash
# Smooth mapping run: smooth_map_run.sh NAME MINUTES
#  - BASE=<map> (e.g. house_live_20261207i): continue from that saved map instead of a fresh one. Backs the base up to
#    maps/lidar/_backup/, finds Rover's pose by matching a live scan against the base map (tools/rover_live_map/scanmatch.py,
#    or START_POSE="X Y YAW_DEG" as the search guess), deserialises the posegraph at that pose (START_AT_GIVEN_POSE) and
#    checks the SLAM pose against the walls before driving; aborts (nothing moves) if the match is weak (score < MATCH_MIN,
#    default 0.8; lower it with START_POSE only when furniture has moved since the base map, e.g. 0.65).
#    KEEPOUT defaults to maps/lidar/keepout/<BASE>.json when it exists, since the map frame then matches.
#  - fresh slam_toolbox, live PNG every 20 s, map-pose helper for steer.py
#  - rosbag of scan/imu/odom/tf/cmd_vel to /data/swarm/logs/bags/NAME_<time>
#  - rover_map_guard (SLAM vs gyro yaw) + autosave NAME_autoHHMM after 60 s, then every 4 min (skipped once the guard trips)
#  - KEEPOUT=maps/lidar/keepout/<map>.json (optional): no-go zones in the map frame for frontier.py and rover_smooth_drive.
#    Only valid when SLAM runs in that map's frame (continued from its posegraph), so it is off unless set.
#  - Fresh map with REF_POSE="X Y YAW_DEG" (Rover's pose on a reference map, e.g. from scanmatch.py) and REF_KEEPOUT="a.json b.json"
#    (zones in that map's frame): the zones are moved into the fresh SLAM frame (keepout_xform.py) and used as KEEPOUT,
#    e.g. to fence a local remap and keep the glass door out.
#  - rover_smooth_drive + steer.py for MINUTES. End early: touch /data/swarm/logs/smooth/STOP. Clean up: smooth_end.sh
set -u
NAME=${1:?name}; MIN=${2:-40}
R=/data/swarm/robot-swarm-brain; L=$R/maps/lidar; S=/data/swarm/logs/smooth
mkdir -p $S /data/swarm/logs/bags; rm -f $S/STOP $S/GUARD_TRIP
echo "=== $(date) smooth_map_run $NAME ${MIN}min" >> $L/manual_map.log
BASE=${BASE:-}; [ -n "$BASE" ] && [ -z "${KEEPOUT:-}" ] && [ -f "$L/keepout/$BASE.json" ] && KEEPOUT=maps/lidar/keepout/$BASE.json
KEEPOUT=${KEEPOUT:-}; [ -n "$KEEPOUT" ] && { [ -f "$R/$KEEPOUT" ] || { echo "no keep-out file $R/$KEEPOUT"; exit 1; }; }
# Optional extra masks merged on top. FARWEST_KEEPOUT=1 adds maps/lidar/keepout/far_west_lock.json (x < -3.5): use it
# only if the drive board is locked to the garage AP :3B again. Off by default (both APs allowed, u.FL antenna fitted).
FARWEST_KEEPOUT=${FARWEST_KEEPOUT:-0}; KEEPOUT_EXTRA=${KEEPOUT_EXTRA:-}
[ "$FARWEST_KEEPOUT" = 1 ] && KEEPOUT_EXTRA="$KEEPOUT_EXTRA maps/lidar/keepout/far_west_lock.json"
if [ -n "$(echo $KEEPOUT_EXTRA)" ]; then
  python3 - "$R/maps/lidar/keepout/_active.json" $KEEPOUT $KEEPOUT_EXTRA <<'PY' || exit 1
import json, os, sys
out, files = sys.argv[1], sys.argv[2:]; zones = []
for f in files:
    p = os.path.join(os.environ.get("R", "/data/swarm/robot-swarm-brain"), f)
    zones += json.load(open(p)).get("zones", [])
json.dump({"frame": "map", "note": "merged for this run from " + ", ".join(files), "zones": zones}, open(out, "w"), indent=1)
print("keep-out merged:", ", ".join(z["name"] for z in zones))
PY
  KEEPOUT=maps/lidar/keepout/_active.json
fi
KEEPOUT_FILE=${KEEPOUT:+/opt/fleet/$KEEPOUT} $R/smooth_start.sh
docker restart rover-lidar-slam >/dev/null; sleep 15
ros() { docker exec rover-lidar-slam bash -lc "source /opt/ros/jazzy/setup.bash; $1"; }
if [ -n "$BASE" ]; then
  [ -f "$L/$BASE.posegraph" ] || { echo "no $L/$BASE.posegraph"; exit 1; }
  BK=$L/_backup/${BASE}_$(date +%Y%m%d_%H%M); mkdir -p $BK && cp -p $L/$BASE.* $BK/ && echo "base backed up to $BK"
  docker cp $R/tools/rover_live_map/scanmatch.py rover-lidar-slam:/tmp/scanmatch.py
  M=$(ros "python3 /tmp/scanmatch.py /maps/lidar/$BASE ${START_POSE:---global}" | tail -1); echo "match: $M"
  read MX MY MYAW MSC <<< "$(echo "$M" | python3 -c 'import json,sys; d=json.load(sys.stdin); print(d["x"], d["y"], d["yaw_deg"], d["score"])')"
  python3 -c "import sys; sys.exit(0 if float('${MSC:-0}') >= float('${MATCH_MIN:-0.8}') else 1)" || { echo "scan match too weak (${MSC:-none} < ${MATCH_MIN:-0.8}); not driving"; exit 1; }
  TH=$(python3 -c "import math; print(math.radians($MYAW))")
  ros "timeout 60 ros2 service call /slam_toolbox/deserialize_map slam_toolbox/srv/DeserializePoseGraph \"{filename: '/maps/lidar/$BASE', match_type: 2, initial_pose: {x: $MX, y: $MY, theta: $TH}}\"" | tail -2
  sleep 8
  V=$(ros "python3 /tmp/scanmatch.py /maps/lidar/$BASE --tf" | tail -1); echo "verify: $V"
  echo "$V" | python3 -c "import json,sys,math; d=json.load(sys.stdin); e=math.hypot(d['x']-$MX,d['y']-$MY); a=abs((d['yaw_deg']-$MYAW+180)%360-180); print(f'slam vs match: {e:.2f} m {a:.1f} deg'); sys.exit(0 if d['score']>=${MATCH_MIN:-0.8} and e<0.2 and a<5 else 1)" \
    || { echo "SLAM pose does not sit on the base map walls; not driving"; exit 1; }
  ros "cp /tmp/scanmatch.json /tmp/scanmatch_verify.json"
fi
docker cp $R/tools/rover_live_map/mpose.py rover-lidar-slam:/tmp/mpose.py
if [ -z "$BASE" ] && [ -n "${REF_POSE:-}" ] && [ -n "${REF_KEEPOUT:-}" ]; then
  docker exec rover-lidar-slam rm -f /tmp/mpose.json; docker exec -d rover-lidar-slam bash -lc "source /opt/ros/jazzy/setup.bash; python3 /tmp/mpose.py"; sleep 8
  FP=$(docker exec rover-lidar-slam python3 -c "import json; d=json.load(open('/tmp/mpose.json')); print(d['x'], d['y'], d['yaw'])") || { echo "no fresh pose; not driving"; exit 1; }
  echo "fresh pose: $FP (ref $REF_POSE)"; docker exec rover-lidar-slam pkill -f "python3 /tmp/mpose.py"
  KO=maps/lidar/keepout/_fresh_active.json
  (cd $R && python3 tools/rover_live_map/keepout_xform.py $KO "$REF_POSE" "$FP" $REF_KEEPOUT) || exit 1
  KEEPOUT=$KO; KEEPOUT_FILE=/opt/fleet/$KO $R/smooth_start.sh
fi
docker exec -d rover-lidar-slam bash -lc "source /opt/ros/jazzy/setup.bash; while true; do timeout 15 python3 /maps/lidar/render_map_png.py /maps/lidar/${NAME}_live >/dev/null 2>&1; sleep 20; done"
docker exec rover-lidar-slam rm -f /tmp/gb_blacklist.json /tmp/map.npy
docker cp $R/tools/rover_live_map/frontier.py rover-lidar-slam:/tmp/frontier.py
docker cp $R/tools/rover_live_map/keepout.py rover-lidar-slam:/tmp/keepout.py; docker exec rover-lidar-slam rm -f /tmp/keepout.json
[ -n "$KEEPOUT" ] && docker cp "$R/$KEEPOUT" rover-lidar-slam:/tmp/keepout.json && echo "keep-out zones: $KEEPOUT"
docker exec -d rover-lidar-slam bash -lc "source /opt/ros/jazzy/setup.bash; python3 /tmp/mpose.py"
docker cp $R/tools/rover_live_map/wifimon.py rover-lidar-slam:/tmp/wifimon.py; docker exec rover-lidar-slam pkill -f "python3 /tmp/wifimon.py"; docker exec rover-lidar-slam rm -f /tmp/wifimon.jsonl; docker exec -d rover-lidar-slam bash -lc "source /opt/ros/jazzy/setup.bash; python3 /tmp/wifimon.py"
pkill -f "ping -D -i 0.2 192.168.3.71" 2>/dev/null; nohup ping -D -i 0.2 192.168.3.71 > $S/ping_${NAME}.txt 2>&1 &
docker rm -f rover-bag rover-guard >/dev/null 2>&1
docker run -d --name rover-bag --network host -e ROS_DOMAIN_ID=0 -e FASTRTPS_DEFAULT_PROFILES_FILE=/opt/fleet/fastdds_udp.xml \
  -v $R:/opt/fleet:ro -v /data/swarm/logs:/logs ros:jazzy-ros-base bash -c "source /opt/ros/jazzy/setup.bash && exec ros2 bag record -s sqlite3 --qos-profile-overrides-path /opt/fleet/maps/lidar/bag_qos.yaml -o /logs/bags/${NAME}_$(date +%H%M) /rover/scan_sync /rover/scan /imu/data /rover/imu/stamped /rover/odom/wheel /odometry/filtered /tf /tf_static /cmd_vel /rover/odom/imu_ok /rover/bump /rover/stall /rover/drive_diag /rover/tof/wifi" >/dev/null
docker run -d --name rover-guard --network host -e TZ=Australia/Melbourne -e ROS_DOMAIN_ID=0 -e FASTRTPS_DEFAULT_PROFILES_FILE=/opt/fleet/fastdds_udp.xml \
  -v $R:/opt/fleet:ro -v /data/swarm/logs:/logs ros:jazzy-ros-base bash -c "source /opt/ros/jazzy/setup.bash && exec python3 -u /opt/fleet/rover_map_guard.py" >/dev/null
nohup bash -c "sleep 60; first=1; while true; do [ -z \$first ] && sleep 240; first=; [ -e $S/GUARD_TRIP ] && continue; cd $L && timeout 90 bash save_manual_map.sh ${NAME}_auto\$(date +%H%M) >/dev/null 2>&1 && echo \"\$(date +%T) autosave ${NAME}_auto\$(date +%H%M)\" >> $S/autosave.log; done" >/dev/null 2>&1 &
echo $! > $S/autosave.pid
sleep 5
CRUISE=${CRUISE:-0.10} nohup python3 $R/tools/rover_live_map/steer.py $MIN > $S/steer_${NAME}.log 2>&1 &
echo "run $NAME started: steer ${MIN} min, guard + bag + autosave on"
