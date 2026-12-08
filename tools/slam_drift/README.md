# slam_drift: offline SLAM A/B replays for Rover

Replays a recorded mapping bag through slam_toolbox in an isolated container (`--network none`,
ROS_DOMAIN_ID 77), so nothing reaches the robot or the live stack. Everything runs on the NUC.

```
# 1. build a replay bag (odom->base_link + /scan_live, /scan_mid, /scan_deskew)
bash tools/slam_drift/run.sh prep_replay.py /logs/bags/BAG /work/rp_NAME [ODOM_SHIFT_S] [ekf|imu]
# 2. param variants from the live params (ang1, noloop, strict, travel3, ang1strict)
bash tools/slam_drift/params/mk.sh
# 3. replay (1x, live timing) -> /data/swarm/drift/out/NAME.{pgm,yaml,json}
bash tools/slam_drift/replay.sh NAME rp_NAME /scan_deskew maps/lidar/mapper_params_online_async.yaml 1.0 0.05
# 4. score / render (anywhere with numpy + opencv)
python3 tools/slam_drift/mapscore.py out/NAME.yaml
python3 tools/slam_drift/render.py out.png NAME1 NAME2 ...
bash tools/slam_drift/stop_replays.sh   # removes all drift_* containers
```

Diagnostics: `bagstats.py` (rates, gaps, stamp jitter), `lag.py` (odom vs scan-match time offset),
`odomcheck.py` (turn error vs IMU gaps and turn rate), `gapcheck.py` (per IMU dropout forensics),
`test_deskew.py` (synthetic check of `maps/lidar/scan_deskew.py`).

Metric (`mapscore.py`): `double_frac` = share of wall cells that have a second parallel wall 10-35 cm away
across a gap (ghost walls); `thick_cm` = wall thickness; `wall_per_free`. Lower is crisper.
Replays are deterministic: a repeated replay gives identical scores.

## Result, house_full_20261209a (16.6 min bag), 0.05 m grid

| variant | double_frac | thick cm | map->odom jumps >2 deg | max jump deg |
|---|---|---|---|---|
| live config (baseline) | 0.442 | 14.6 | 22 | 11.0 |
| 0.025 m grid | 0.395 | 14.9 | 22 | 11.0 |
| mid-revolution stamp | 0.392 | 15.2 | 21 | 7.0 |
| deskew | 0.309 | 12.8 | 17 | 7.2 |
| gyro-only yaw (no wheel yaw) | 0.328 | 12.2 | 24 | 11.0 |
| no loop closing | 0.350 | 11.6 | 17 | 11.0 |
| angle penalty 1 / +-20 deg | 0.349 | 13.4 | 20 | 14.6 |
| min travel 0.3 | 0.450 | 11.9 | 14 | 14.4 |
| strict loop closure | 0.241 | 11.7 | 19 | 11.0 |
| deskew + strict | 0.244 | 10.4 | 13 | 7.0 |
| **deskew + strict + gyro-only yaw (adopted)** | **0.241** | **10.8** | **9** | **5.6** |

The baseline's loop closures at 487-491 s (+6.1, +5.5, +4.9 deg) are the start of the ~8-9 min warp; strict
loop closure removes them. The +-11 deg jumps at 310-351 s come from scan matching on skewed scans with a
scaled odom yaw; deskew + gyro-only yaw removes them. house_fw_20261209a scores 0.14-0.15 in every variant.
