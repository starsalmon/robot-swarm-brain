#!/bin/bash
# Stop all offline replay containers (drift_*). Touches nothing else.
for c in $(docker ps --format '{{.Names}}' | grep '^drift_'); do docker rm -f "$c" >/dev/null && echo "stopped $c"; done
