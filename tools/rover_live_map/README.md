# Rover live mapping driver (assistant-driven, 2026-12-07)

Real-time manual mapping on top of `rover_pilot.py` (start with `pilot_start.sh`; end with `pilot_end.sh`).
The pilot keeps doing its 20 Hz lidar/L8/bump safety checks. Nothing here writes /fleet/allow_drive.

- `mpose.py`: runs inside `rover-lidar-slam` (`docker cp` it to /tmp, then `docker exec -d`). Writes the map->base_link pose
  to /tmp/mpose.json at 5 Hz and the /map grid to /tmp/map.npy every 4 s.
- `frontier.py`: runs inside `rover-lidar-slam` too. BFS over the inflated free space (0.25 m) to the nearest reachable frontier
  and returns the path pruned to straight legs (legs keep 0.15 m more clearance) and its length; `PREFER` (box/polygon) picks frontiers in a region, `PREFER_MODE=toward` also leads
  toward a region not mapped yet; `to PX PY TX TY` plans to a point; `bl X Y` blacklists a goal (0.8 m).
- `d.py CMD...`: the host-side CLI. `fwd V T [W]`, `rot DEG`, `head DEG`, `face X Y`, `to X Y`, `topx PX PY`, `explore`, `scan360`, `look`, `mp`.
  Turns are short in-place bursts (0.12-0.32 s) checked against the SLAM yaw, because the firmware spins at ~120 deg/s whatever
  `w` is asked for, so one long turn overshoots by 40-50 deg. Legs are straight (`w=0`) and re-aimed between legs.
- `yawcmp.py`: compares gyro, EKF, wheel and SLAM yaw during a turn.

## Smooth continuous mapping (preferred, 2026-12-07)

Stop-start bursts smeared the map, so live mapping now uses a continuous controller:

- `rover_smooth_drive.py` (repo root; `smooth_start.sh` / `smooth_end.sh`): 20 Hz `/cmd_vel`, follow-the-gap over
  body-wide lidar corridors biased to a goal, eased accel/decel, cruise command 0.25 (~66% actual PWM), gentle arcs (angular.z slewed and
  capped at the firmware mix's 0.06 differential), slows near obstacles, stops on corridor < 0.20 m / L8 / bump / stall,
  coasts at 0.06 m/s on a lidar gap > 0.35 s and stops after 1 s. On a path (`wp_follow.py`): pure pursuit on the
  pruned path (straight legs, carrot 0.9 m ahead), rolling corners on its ~1.2 m minimum arc at the slowest speed; the
  path bias outweighs a wider gap off the path. It turns in place only when the carrot is behind (> 135 deg), as one
  continuous gyro-rate-capped turn with its direction fixed, until within 25 deg (another needs > 160 deg for 4 s), and
  only with 0.20 m clear all round. Dead-end turns are continuous too; any turn stops and backs out (rear corridor
  checked) when something inside 0.20 m gets closer while turning, and never raises power into a contact.
  Goal: `/data/swarm/logs/smooth/goal.json`; status: `/data/swarm/logs/smooth/status.json`.
  Drive switch: it follows `/fleet/allow_drive` (read only). Switch off, or no message for 3 s: it sends one zero `/cmd_vel` and `/rover/session` false,
  then nothing (status `why` = "stop: drive switch off"), so while the switch is off the HA bridge is the only `/cmd_vel` publisher. `steer.py` waits and its
  stall / immobility timers do not run during that time.
  Spin exit: any spin that ends (goal-turn cut, blocked / no-gap / bump spin reaching open floor, timeout, IMU pause) leaves no angular command: v = w = 0 for
  `SPIN_HOLD_S` (1.2 s) while the wheels coast. A goal turn is cut when its predicted landing (turned + 0.42 s x gyro rate + accel term, plus the turn since the last
  IMU sample) reaches the target heading; a non-goal spin ends when the heading it will coast to is open.
- `steer.py MINUTES`: keeps feeding reachable frontiers (via `frontier.py` in `rover-lidar-slam`) as waypoints without
  stopping the rover, re-planning every 10 s. Each goal is tracked by its planned path length (`progress.py`): no 0.4 m
  shortening in 45 s, or over its time budget (60 s + 25 s per metre), blacklists it and the next frontier is taken.
  `REGIONS` (from `maps/lidar/explore_regions/<map>.json`, moved into the live frame by `smooth_map_run.sh`): rooms to finish
  first, nearest first (currently the far-west and NW rooms), then nearest frontier. `touch /data/swarm/logs/smooth/STOP` ends it.
- `escape.py`: pinned-body escape. Rover is a rectangle (nose 0.12, rear 0.12, half-width 0.13 m from the lidar: its real width, since it rolls with walls 13-16 cm beside the lidar; turns about the lidar; the corridor ahead that must be clear stays 0.17 m half-width) and each candidate motion (back/forward on a straight or 1.2 m arc, in-place turn) is swept in 2 cm / 2 degree steps over the lidar returns; no return may get closer to the footprint than it is now (or 2 cm if farther). `rover_smooth_drive.py` uses it only when blocked with no room to turn, the straight back-off corridor is blocked, and it picks a fixed-slow roll or turn (forward only with L8 clear); with no safe motion, or on the third pin in 120 s (or turn-blocked / spin-stuck 3 times in 120 s, or 6 bump/stall events in 45 s without moving 0.3 m), the goal fails: `rover_smooth_drive.py` stops, bumps `fails` in `status.json` and holds stopped until a different goal arrives; `steer.py` blacklists that goal (0.8 m) and 1.5 m around it for 5 min (`FAIL_BAN_M`, `FAIL_BAN_S`) and plans another. A run ends only on STOP, the timer, or `progress.Immobility` (still within 0.25 m for 60 s through 3 goal failures). `test_run_loop.py` (repo root) runs the real `Smooth.step()`, `steer.main()` and `frontier.py` against a kinematic Rover in a walled house on a fake clock: whole-house exploring, e/f/g-style goal failures mid-run, and an entombed Rover (the only case that ends the run). `test_step.py` runs `Smooth.step()` on those scans and in a kinematic wall world (`bash` in the ROS image with `ROS_DOMAIN_ID=77`).
- `test_spin.py` (repo root, ROS image, `ROS_DOMAIN_ID=77`): the real `Smooth.step()` against `rover_model.py` (the drive board spin / arc mix, wheel ramps, command latency) with IMU gaps and a second `/cmd_vel` publisher sending zeros every 0.5 s: spin exit, goal-turn landing, IMU lost mid-spin, the drive switch.
- `test_explore.py`: offline tests (no ROS, no motion): goal give-up on the logged circling episodes, pure-pursuit following
  with Rover's turn radius, the turn gate, the run-c wedge, path pruning, region frontiers. Run with `bash tools/slam_drift/run.sh ../rover_live_map/test_explore.py`. Also the pinned-escape cases on real scans of the run-d wedge and the run-c door jamb (`testdata/escape_scans.json`).

## Yaw-robust mapping runs (2026-12-07)
- `rover_odom.py` unwraps the board's integrated yaw into a gap-proof continuous yaw (rebases on board reboot / stamp jumps, drops >45 deg glitches); the EKF fuses that yaw (`imu0_relative`), so Wi-Fi IMU dropouts no longer freeze heading.
- `rover_smooth_drive.py` pauses on IMU gaps (>0.5 s or imu_ok false) and resumes 1 s after recovery; in-place turns are continuous.
- `rover_map_guard.py` stops Rover (STOP + GUARD_TRIP) if SLAM and gyro yaw deltas disagree by >25 deg over 4 s; autosave stops once tripped.
- `./smooth_map_run.sh NAME MINUTES` = fresh SLAM, smooth controller, guard, rosbag (/data/swarm/logs/bags), autosave every 240 s, steer. `./smooth_end.sh` tears it all down.

- `linklog.py` (run inside `rover-lidar-slam` next to a mapping run): one JSON line per second to `/tmp/linklog.jsonl` with, per board, BSSID / RSSI / channel / Wi-Fi disconnects / micro-ROS session counts (drive board from `/rover/drive_diag`, ProS3 from `/rover/tof/wifi`, cam from `GET /status`), plus ages of L8, scan, IMU gap, wheel ticks and the map pose. Pair it with `ping -D -i 0.5 192.168.3.<board>` per board to tie link drops to position and AP.
