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

## Smooth continuous mapping (preferred, 2026-12-07)

Stop-start bursts smeared the map, so live mapping now uses a continuous controller:

- `rover_smooth_drive.py` (repo root; `smooth_start.sh` / `smooth_end.sh`): 20 Hz `/cmd_vel`, follow-the-gap over
  body-wide lidar corridors biased to a goal, eased accel/decel, cruise ~0.13 m/s, gentle arcs (angular.z slewed and
  capped at the firmware mix's 0.06 differential), slows near obstacles, stops on corridor < 0.20 m / L8 / bump / stall,
  coasts at 0.06 m/s on a lidar gap > 0.35 s and stops after 1 s. Slow spin only at dead ends.
  Goal: `/data/swarm/logs/smooth/goal.json`; status: `/data/swarm/logs/smooth/status.json`.
- `steer.py MINUTES`: keeps feeding the nearest reachable frontier (via `frontier.py` in `rover-lidar-slam`) as
  waypoints without stopping the rover; blacklists goals with no progress for 25 s. `touch /data/swarm/logs/smooth/STOP` ends it.
