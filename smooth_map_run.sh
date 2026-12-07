#!/bin/bash
# Fresh smooth mapping run: smooth_map_run.sh NAME MINUTES
#  - fresh slam_toolbox, live PNG every 20 s, map-pose helper for steer.py
#  - rosbag of scan/imu/odom/tf/cmd_vel to /data/swarm/logs/bags/NAME_<time>
#  - rover_map_guard (SLAM vs gyro yaw) + autosave NAME_autoHHMM after 60 s, then every 4 min (skipped once the guard trips)
#  - KEEPOUT=maps/lidar/keepout/<map>.json (optional): no-go zones in the map frame for frontier.py and rover_smooth_drive.
#    Only valid when SLAM runs in that map's frame (continued from its posegraph), so it is off unless set.
#  - rover_smooth_drive + steer.py for MINUTES. End early: touch /data/swarm/logs/smooth/STOP. Clean up: smooth_end.sh
set -u
NAME=${1:?name}; MIN=${2:-40}
R=/data/swarm/robot-swarm-brain; L=$R/maps/lidar; S=/data/swarm/logs/smooth
mkdir -p $S /data/swarm/logs/bags; rm -f $S/STOP $S/GUARD_TRIP
echo "=== $(date) smooth_map_run $NAME ${MIN}min" >> $L/manual_map.log
KEEPOUT=${KEEPOUT:-}; [ -n "$KEEPOUT" ] && { [ -f "$R/$KEEPOUT" ] || { echo "no keep-out file $R/$KEEPOUT"; exit 1; }; }
KEEPOUT_FILE=${KEEPOUT:+/opt/fleet/$KEEPOUT} $R/smooth_start.sh
docker restart rover-lidar-slam >/dev/null; sleep 15
docker exec -d rover-lidar-slam bash -lc "source /opt/ros/jazzy/setup.bash; while true; do timeout 15 python3 /maps/lidar/render_map_png.py /maps/lidar/${NAME}_live >/dev/null 2>&1; sleep 20; done"
docker exec rover-lidar-slam rm -f /tmp/gb_blacklist.json /tmp/map.npy
docker cp $R/tools/rover_live_map/mpose.py rover-lidar-slam:/tmp/mpose.py; docker cp $R/tools/rover_live_map/frontier.py rover-lidar-slam:/tmp/frontier.py
docker cp $R/tools/rover_live_map/keepout.py rover-lidar-slam:/tmp/keepout.py; docker exec rover-lidar-slam rm -f /tmp/keepout.json
[ -n "$KEEPOUT" ] && docker cp "$R/$KEEPOUT" rover-lidar-slam:/tmp/keepout.json && echo "keep-out zones: $KEEPOUT"
docker exec -d rover-lidar-slam bash -lc "source /opt/ros/jazzy/setup.bash; python3 /tmp/mpose.py"
docker rm -f rover-bag rover-guard >/dev/null 2>&1
docker run -d --name rover-bag --network host -e ROS_DOMAIN_ID=0 -e FASTRTPS_DEFAULT_PROFILES_FILE=/opt/fleet/fastdds_udp.xml \
  -v $R:/opt/fleet:ro -v /data/swarm/logs:/logs ros:jazzy-ros-base bash -c "source /opt/ros/jazzy/setup.bash && exec ros2 bag record -s sqlite3 -o /logs/bags/${NAME}_$(date +%H%M) /rover/scan_sync /rover/scan /imu/data /rover/imu/stamped /rover/odom/wheel /odometry/filtered /tf /tf_static /cmd_vel /rover/odom/imu_ok /rover/bump /rover/stall /rover/drive_diag /rover/tof/wifi" >/dev/null
docker run -d --name rover-guard --network host -e TZ=Australia/Melbourne -e ROS_DOMAIN_ID=0 -e FASTRTPS_DEFAULT_PROFILES_FILE=/opt/fleet/fastdds_udp.xml \
  -v $R:/opt/fleet:ro -v /data/swarm/logs:/logs ros:jazzy-ros-base bash -c "source /opt/ros/jazzy/setup.bash && exec python3 -u /opt/fleet/rover_map_guard.py" >/dev/null
nohup bash -c "sleep 60; first=1; while true; do [ -z \$first ] && sleep 240; first=; [ -e $S/GUARD_TRIP ] && continue; cd $L && timeout 90 bash save_manual_map.sh ${NAME}_auto\$(date +%H%M) >/dev/null 2>&1 && echo \"\$(date +%T) autosave ${NAME}_auto\$(date +%H%M)\" >> $S/autosave.log; done" >/dev/null 2>&1 &
echo $! > $S/autosave.pid
sleep 5
CRUISE=${CRUISE:-0.10} nohup python3 $R/tools/rover_live_map/steer.py $MIN > $S/steer_${NAME}.log 2>&1 &
echo "run $NAME started: steer ${MIN} min, guard + bag + autosave on"
