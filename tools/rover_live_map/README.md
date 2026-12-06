# Rover live mapping driver (assistant-driven, 2026-12-07)

Real-time manual mapping on top of `rover_pilot.py` (start with `pilot_start.sh`; end with `pilot_end.sh`).
The pilot keeps doing its 20 Hz lidar/L8/bump safety checks. Nothing here touches /fleet/allow_drive.

- `mpose.py`: runs inside `rover-lidar-slam` (`docker cp` it to /tmp, then `docker exec -d`). Writes the map->base_link pose
  to /tmp/mpose.json at 5 Hz and the /map grid to /tmp/map.npy every 4 s.
- `frontier.py`: runs inside `rover-lidar-slam` too. BFS to the nearest reachable frontier (0.25 m inflation) and returns waypoints.
- `d.py CMD...`: the host-side CLI. `fwd V T [W]`, `rot DEG`, `head DEG`, `face X Y`, `to X Y`, `topx PX PY`, `explore`, `scan360`, `look`, `mp`.
  Turns are short in-place bursts (0.12-0.32 s) checked against the SLAM yaw, because the firmware spins at ~120 deg/s whatever
  `w` is asked for, so one long turn overshoots by 40-50 deg. Legs are straight (`w=0`) and re-aimed between legs.
- `yawcmp.py`: compares gyro, EKF, wheel and SLAM yaw during a turn.
