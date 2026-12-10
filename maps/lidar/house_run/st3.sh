#!/bin/bash
export TZ=Australia/Melbourne
R=/data/swarm/robot-swarm-brain/maps/lidar/house_run
echo "======= STATUS $(date '+%Y-%m-%d %T %Z') ======="
echo "state=$(cat $R/babysit.state 2>/dev/null) sup=$(pgrep -f house_supervisor.py | wc -l) bs=$(pgrep -f babysit.sh | grep -v pgrep | wc -l) stop=$(test -f $R/stop.flag && echo YES || echo no) quit=$(test -f $R/babysit.quit && echo YES || echo no)"
tail -4 $R/babysit.log | cut -c1-230
echo "--- supervisor ---"
grep -E "STOP requested|house covered|ABORT|WARN|HALT|session started|Go tap" $R/supervisor.log | tail -4 | cut -c1-230
grep "run [0-9]" $R/supervisor.log | tail -3 | cut -c1-230
echo "--- live/track ---"
python3 $R/st3_stat.py
echo "--- sessions 3m ---"
docker logs --since 3m microros-agent 2>&1 | grep -i 'session established' | sed 's/\x1b\[[0-9;]*m//g' | while read a rest; do t=${a#[}; t=${t%%.*}; echo "$(date -d @$t +%T) ${rest##* }"; done | tail -8
echo "sess_count_3m=$(docker logs --since 3m microros-agent 2>&1 | grep -ci 'session established')"
echo "=== DONE $(date '+%T %Z') ==="
