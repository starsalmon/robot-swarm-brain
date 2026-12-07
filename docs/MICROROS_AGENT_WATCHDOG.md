# micro-ROS agent health watchdog

The NUC runs a single `microros-agent` container (`microros/micro-ros-agent:jazzy`,
`udp4 --port 8888`, host network, `restart: unless-stopped`) for every ESP
client. Two failure modes have shown up in production:

1. **Session re-establish storms.** A client (or the agent, once it has gone
   stale) logs `session re-established` at about 1 Hz. In November 2026 this
   coincided with powered-off bots whose Fast DDS participants were still in
   the ROS graph after 40 hours of agent uptime. `CLIENT_DEAD_TIME` (30 s)
   reaped the XRCE sessions, but the participants were not torn down. A
   `docker restart microros-agent` cleared the stale nodes and stopped the
   loop for the boards that were actually on.
2. **Stale advertised micro-ROS nodes.** A known client node (for example
   `/bot1/mini_bot`) stays in `ros2 node list` after the board is unreachable.

This watchdog is the operational fix. It does **not** auto-pull a newer
agent image: the current Docker Hub `jazzy` tag is still built around the
same Micro-XRCE-DDS agent, and a newer digest may still leak participants.
Compare digests before upgrading; the watchdog only logs what Hub reports.

## What it does

- Polls `docker logs --timestamps` on `microros-agent` for `session
  established`, `session re-established`, and `session closed`.
- **Storm:** if one IP has at least 8 re-establishes in 15 s and that rate
  holds for 45 s, restart the container.
- **Stale participant:** if a configured micro-ROS node is advertised
  (`ros2 node list --no-daemon` inside `fleet-brain`) and its IP does not
  answer ping for 10 minutes (`stale_confirm_s` 600), restart the container,
  but **only when no other configured client is live** (`stale_spare_healthy`).
  Every board shares this one agent, so a restart drops every live session; a
  board that is off or out of Wi-Fi range is not an agent fault and is not worth
  killing the healthy boards for (2026-12-07: Rover's drive board went out of
  range mid-run and the restart took the ProS3 lidar down). The leftover
  participant is logged once and cleared later, when no live board would be hit.
  A healthy XRCE session does not log per-message activity, so a quiet but
  reachable board is not treated as stale.
- Cooldown: 15 minutes between restarts.
- Logs to journald and `/data/swarm/logs/microros-agent-watchdog.log`.
- Disable restarts without stopping the service:
  `touch /data/swarm/run/microros-agent-watchdog.disable`.

It never writes `/fleet/allow_drive`, never talks telnet, and never issues
motion commands.

## Install on the NUC

From a checkout of this branch (`fix/rover-qos-signed-odom-20261120` or later
main, once merged):

```bash
cd /data/swarm/robot-swarm-brain
./tools/install_microros_agent_watchdog.sh
```

The script copies the program to `/data/swarm/lib/microros-agent-watchdog/`,
installs `nuc/microros-agent-watchdog.service`, and enables it. Re-running
updates the program but keeps a locally edited JSON config (repo defaults
are written to `.example`).

Manual one-shot check (no restart unless you omit `--dry-run`):

```bash
python3 /data/swarm/lib/microros-agent-watchdog/microros_agent_watchdog.py \
  --config /data/swarm/lib/microros-agent-watchdog/microros_agent_watchdog.json \
  --once --dry-run
```

## Client map

Edit `/data/swarm/lib/microros-agent-watchdog/microros_agent_watchdog.json`
(or `config/microros_agent_watchdog.json` in the repo) and add `node` / `ip`
pairs for every ESP client. Storm detection is by IP in the agent logs and
does not need this map. Stale-node detection does. Known starting points:

| Node | IP |
|------|----|
| `/jazz/jazz_esp32` | 192.168.3.40 |
| `/jazz/jazz_feather` | 192.168.3.73 |
| `/lego_rover_esp32` | 192.168.3.71 |
| `/lego_rover_tof` | 192.168.3.241 (Rover Pro S3 lidar/ToF board, MAC 68:ee:8f:d8:f5:58) |
| `/bot3/beeper` | 192.168.3.240 |

192.168.3.241 is Rover's Pro S3, not Beeper (commit f04b21c's message got this wrong; its .240 fix for Beeper is right).
Add `/bot1/mini_bot` and `/bot2/tracked_bot` when their current IPs are confirmed.

## Service commands

```bash
sudo systemctl status microros-agent-watchdog
journalctl -u microros-agent-watchdog -f
sudo systemctl restart microros-agent-watchdog
```
