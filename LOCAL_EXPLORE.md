# Rover local explore (default EXPLORE, 2026-11-30)

Fully local version of the 30 Nov "play run" driving (look -> decide -> short move), no images or decisions leave the NUC.

## Files (robot-swarm-brain)
- `rover_local_explore.py` (new): `LocalExplorer(Explorer)` + `Planner` (frontier BFS on the slam_toolbox map). Pure Python + numpy.
- `rover_behaviour.py` (changed): EXPLORE uses `LocalExplorer` unless mode is `classic`. Feeds it lidar points, EKF pose,
  `/map`, map->odom tf, battery, `/rover/vision/label`. In local mode the classic recovery layers (unstick_explore, boxed
  backup, wedge escape, NO_REVERSE pivot) are skipped; the guard, tail rule, V_FLOOR and rear guard still apply.
  LocalExplorer only steps while allow_drive and Go are on. Status JSON gains `explore_mode` and `explore`.
  Backup of the previous file: `rover_behaviour.py.bak-20261130-localexplore`.
- `rover_vision.py` (new): Ollama VLM (default gemma3:4b, NUC RTX 2060) labels the AI cam frame every ~4.5 s while
  exploring -> `/rover/vision/label`; callouts on `/rover/speech/say`; journal lines + frames.
- `rover_vision.sh` (new): (re)starts the `rover-vision` container (restart unless-stopped).
- `rover_explore_dryrun.py` (new): prints what the local explorer would do from live sensors; publishes nothing.
- `rover_explore_babysit.py` (new): timed floor test helper — presses software Go only when `allow_drive` is on and explore mode is `local`, watches `/rover/behaviour/status`, bump/stall, and front ToF/L8 freshness, and sends E-stop (`/rover/button_event` 3) at the end or on odd behaviour. Never touches `/fleet/allow_drive`. Usage: `python3 rover_explore_babysit.py SECONDS`.
- `explore_mode.sh` (new): `./explore_mode.sh classic|local` (writes `config/explore_mode`, picked up within 1 s).
- Play-run tooling: `rover_pilot.py`, `pilot.py`, `pilot_start.sh`, `pilot_end.sh`, `rover_play.py`, `rover_play.sh`, `rover_play_status.sh`, `map_dump.py`.
- Ollama container `ollama` (GPU, 127.0.0.1:11434, models in /data/ollama: gemma3:4b, qwen2.5vl:3b, moondream).

## Front ToF guard (all modes)
In long open hallways the L8 centre columns and front VL53 often stream valid frames with "no target" (beyond ~3 m) while the 360° lidar shows clear corridor. The guard used to treat that as no trusted forward range and held Rover still for many seconds.

Now, when ToF/L8 are still streaming and lidar ahead is at least **1.5 m** (`LIDAR_FAR_M`), "no target" counts as clear open floor. **Real dropouts** (stale sensors) and **anything within 0.20 m** on L8 or front ToF still block forward driving.

## Frozen map fallback
`slam_toolbox` only re-stamps `/map` when it integrates scans (~every 0.15 m of travel). If Rover has driven more than **1 m** (`LOCAL_MAP_STALE_M`) with no map update, `LocalExplorer` treats the map as stale (seen on 30 Nov when slam hung once). Frontier goals are dropped; steering falls back to lidar open space and unvisited bearings until the map moves again.

## Switch
- Default: local. Old explore: `./explore_mode.sh classic`, or publish String `classic` on `/rover/explore/mode`,
  or env `EXPLORE_MODE=classic`. Remove `config/explore_mode` to go back to the default.