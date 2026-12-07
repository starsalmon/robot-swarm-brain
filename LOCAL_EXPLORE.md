# Rover local explore (default EXPLORE, 2026-11-30)

Fully local version of the 30 Nov "play run" driving (look -> decide -> short move), no images or decisions leave the NUC.

## Files (robot-swarm-brain, uncommitted)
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
- `explore_mode.sh` (new): `./explore_mode.sh classic|local` (writes `config/explore_mode`, picked up within 1 s).
- Ollama container `ollama` (GPU, 127.0.0.1:11434, models in /data/ollama: gemma3:4b, qwen2.5vl:3b, moondream).

## Switch
- Default: local. Old explore: `./explore_mode.sh classic`, or publish String `classic` on `/rover/explore/mode`,
  or env `EXPLORE_MODE=classic`. Remove `config/explore_mode` to go back to the default.
