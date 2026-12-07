#!/bin/bash
# End smooth drive mode: stop rover-smooth, restart rover-behaviour.
echo '{"mode":"stop"}' > /data/swarm/logs/smooth/goal.json; sleep 1
docker rm -f rover-smooth >/dev/null 2>&1; docker start rover-behaviour >/dev/null
echo "rover-smooth stopped; rover-behaviour started"
