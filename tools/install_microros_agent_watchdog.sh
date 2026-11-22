#!/bin/bash
# Install the NUC docker micro-ROS agent watchdog as a systemd service.
# Safe to re-run. Does not overwrite a locally edited installed JSON config
# (updates the .example copy instead).
set -euo pipefail
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
DEST=/data/swarm/lib/microros-agent-watchdog
UNIT_SRC="$ROOT/nuc/microros-agent-watchdog.service"
if [[ ! -f "$UNIT_SRC" ]]; then
  echo "missing $UNIT_SRC" >&2
  exit 1
fi
install -d /data/swarm/lib/microros-agent-watchdog /data/swarm/logs /data/swarm/run
install -m 0755 "$ROOT/tools/microros_agent_watchdog.py" "$DEST/microros_agent_watchdog.py"
install -m 0644 "$ROOT/config/microros_agent_watchdog.json" "$DEST/microros_agent_watchdog.json.example"
if [[ ! -f "$DEST/microros_agent_watchdog.json" ]]; then
  install -m 0644 "$ROOT/config/microros_agent_watchdog.json" "$DEST/microros_agent_watchdog.json"
else
  echo "keeping existing $DEST/microros_agent_watchdog.json (see .example for repo defaults)"
fi
sudo install -m 0644 "$UNIT_SRC" /etc/systemd/system/microros-agent-watchdog.service
sudo systemctl daemon-reload
sudo systemctl enable --now microros-agent-watchdog.service
sudo systemctl --no-pager --full status microros-agent-watchdog.service || true
echo "Installed. Logs: journalctl -u microros-agent-watchdog -f"
echo "Also: /data/swarm/logs/microros-agent-watchdog.log"
echo "Disable restarts: touch /data/swarm/run/microros-agent-watchdog.disable"
