# Robot swarm brain (ROS 2 Jazzy)

Shared brain for every robot in the swarm (Rover, Tracker, and the bots still to come), repo `starsalmon/robot-swarm-brain`.

Rover's brain runs on the NUC `brain` (192.168.3.172) as the `rover-brain` container under `/data/swarm/robot-swarm-brain`, with one micro-ROS agent on UDP 8888 for all ESP clients. Rover is dual-board: T-Display drive (`rover-esp`) + Pro S3 ToF (`rover-tof`).

| Doc / file | Purpose |
|------------|---------|
| [docs/FLEET.md](docs/FLEET.md) | Fleet bots, namespaces, hostnames, brain containers |
| [ROVER_BEHAVIOR.md](ROVER_BEHAVIOR.md) | Explore: picture, steer-around, escapes, limits |
| [ROVER_WANDER.md](ROVER_WANDER.md) | Mode roll (cruise / wander / burst) |
| [BUTTON.md](BUTTON.md) | Go / E-stop, topics, ring and speaker cues |
| [WIRING.md](WIRING.md) | Brain env; hardware pins live in `lego-rover-esp32/WIRING.md` |
| [ROADMAP.md](ROADMAP.md) | Unbuilt fleet: Beeper Baby, Jazz, shared dock, IR identity |
| `rover_brain.py`, `explore_controller.py`, `rover_proximity.py`, `rover_wheel_odom.py` | Rover brain node |
| `docker-compose.yml` | Brain stack (synced from the brain) |
| [docs/MICROROS_AGENT_WATCHDOG.md](docs/MICROROS_AGENT_WATCHDOG.md) | NUC micro-ROS agent storm / stale-participant watchdog |


**Firmware:** `../lego-rover-esp32`.

## Rotation

In-place turns are one continuous eased motion: the controller waits for the roll to ease below SPIN_V_OK, then commands both wheels (equal power, opposite directions) at SPIN_W (20% of the usable band), tapering to SPIN_MIN (18%) over the last SPIN_EASE_DEG of the turn. The firmware clamps any in-place spin to 18-30% of the band. After a turn, forward speed is limited until the heading error to the carrot is small (full cruise only under HEAD_OK_DEG = 8 degrees, V_MIN at SLOW_TURN_DEG).

## Goal-turn stopping

A goal turn (in-place, carrot behind) is closed on the IMU yaw: the heading change wanted is captured at the start, progress is the IMU yaw change since then, and the spin command is cut when turned + SPIN_COAST_K (0.45 s) x gyro rate reaches the target minus SPIN_TOL_DEG (10 degrees). Rover then holds still for 1.2 s while the wheels coast. Heading-mode goals use the same in-place turn.
