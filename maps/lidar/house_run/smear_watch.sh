#!/bin/bash
# Watch a fresh house map for duplication / smear. Stop+save via stop.flag if it appears.
# Local NUC helper; no repo changes.
set -u
export TZ=Australia/Melbourne
H=/data/swarm/robot-swarm-brain/maps/lidar/house_run
LOG=$H/smear_watch.log
STOP=$H/smear_watch.stop
say(){ echo "$(date '+%H:%M:%S') $*" | tee -a "$LOG"; }
ros(){ docker exec rover-lidar-slam bash -lc "source /opt/ros/jazzy/setup.bash && $1"; }
halt(){
  say "SMEAR HALT: $*"
  echo "smear: $*" >> $H/smear_watch.reason
  touch $H/stop.flag
}
say "smear_watch up pid $$"
# allow the fresh map to exist and supervisor to start
sleep 20
prev=""
prev_t=$(date +%s)
miss=0
while [ ! -f "$STOP" ] && [ ! -f "$H/stop.flag" ] && [ ! -f "$H/babysit.quit" ]; do
  if [ -f "$H/babysit.state" ]; then
    st=$(cat "$H/babysit.state" 2>/dev/null || true)
    case "$st" in
      HALT_*|QUIT|DONE) say "babysit.state=$st — exiting"; exit 0;;
    esac
  fi
  snap=$(docker exec rover-lidar-slam python3 - <<'PY' 2>/dev/null
import json, math, time
try:
    d=json.load(open("/maps/lidar/house_run/live.json"))
except Exception as e:
    print(json.dumps({"ok": False, "why": "no_live"})); raise SystemExit
p=d.get("pose") or {}
m=d.get("map") or {}
a=d.get("ages") or {}
print(json.dumps({
  "ok": True,
  "t": d.get("wall_t"),
  "x": p.get("x"), "y": p.get("y"), "yaw": p.get("yaw_deg"),
  "occ": m.get("occ"), "free": m.get("free"),
  "w": m.get("w"), "h": m.get("h"),
  "go": d.get("go"), "v": d.get("beh_v"), "wvel": d.get("beh_w"),
  "batt": d.get("batt"), "why": (d.get("why") or "")[:160],
  "front_age": a.get("front"),
}))
PY
)
  echo "$snap" >> $H/smear_watch.samples
  python3 - <<PY
import json,math,os,time,sys
H="/data/swarm/robot-swarm-brain/maps/lidar/house_run"
state_p=H+"/smear_watch.state"
try:
    cur=json.loads('''$snap''')
except Exception:
    sys.exit(0)
if not cur.get("ok"):
    sys.exit(0)
prev=None
if os.path.exists(state_p):
    try: prev=json.load(open(state_p))
    except Exception: prev=None
open(state_p,"w").write(json.dumps(cur))
# official live match every other sample if we have a pose
if prev is None:
    sys.exit(0)
def f(d,k):
    v=d.get(k)
    try: return float(v)
    except Exception: return None
px,py,pyaw=f(prev,"x"),f(prev,"y"),f(prev,"yaw")
cx,cy,cyaw=f(cur,"x"),f(cur,"y"),f(cur,"yaw")
reasons=[]
if None not in (px,py,cx,cy):
    dist=math.hypot(cx-px, cy-py)
    if dist>2.0:
        reasons.append(f"pose jump {dist:.2f} m from ({px:.2f},{py:.2f}) to ({cx:.2f},{cy:.2f})")
if None not in (pyaw,cyaw):
    d=abs((cyaw-pyaw+180)%360-180)
    # allow pivots (w up to 0.14) — 0.14 rad/s * 5s ~ 40 deg; 90+ is a heading snap
    if d>90:
        reasons.append(f"heading jump {d:.1f} deg from {pyaw:.1f} to {cyaw:.1f}")
po,co=f(prev,"occ"),f(cur,"occ")
pf,cf=f(prev,"free"),f(cur,"free")
trav=0 if None in (px,py,cx,cy) else math.hypot(cx-px, cy-py)
if None not in (po,co) and (co-po)>3500 and trav<0.6:
    reasons.append(f"occupied jumped {int(co-po)} cells while travel {trav:.2f} m (possible doubled walls)")
if None not in (pf,cf) and (cf-pf)>8000 and trav<0.6:
    reasons.append(f"free jumped {int(cf-pf)} cells while travel {trav:.2f} m")
pw,ph,cw,ch=f(prev,"w"),f(prev,"h"),f(cur,"w"),f(cur,"h")
if None not in (pw,ph,cw,ch):
    # 0.05 m cells; +200 cells = 10 m in one interval with little motion
    if (abs(cw-pw)>200 or abs(ch-ph)>200) and trav<0.6:
        reasons.append(f"map grid jumped {int(pw)}x{int(ph)} -> {int(cw)}x{int(ch)} while travel {trav:.2f} m")
if reasons:
    open(H+"/smear_watch.reason","w").write(" | ".join(reasons)+"\n")
    print("HALT", "; ".join(reasons))
    sys.exit(2)
print("ok pose=%.2f,%.2f yaw=%.0f occ=%s free=%s grid=%sx%s go=%s v=%s" % (
    cx or 0, cy or 0, cyaw or 0, cur.get("occ"), cur.get("free"), cur.get("w"), cur.get("h"), cur.get("go"), cur.get("v")))
PY
  rc=$?
  if [ "$rc" = "2" ]; then
    halt "$(cat $H/smear_watch.reason 2>/dev/null)"
    exit 2
  fi
  # periodic live-map match once the map has content
  occ=$(python3 -c "import json,os; d=json.load(open('/data/swarm/robot-swarm-brain/maps/lidar/house_run/smear_watch.state')) if os.path.exists('/data/swarm/robot-swarm-brain/maps/lidar/house_run/smear_watch.state') else {}; print(d.get('occ') or 0)" 2>/dev/null || echo 0)
  if [ "${occ%.*}" -gt 400 ] 2>/dev/null; then
    mj=$(ros "timeout 18 python3 /maps/lidar/house_run/map_match_check.py 5 0.55" 2>/dev/null | tail -1 || true)
    echo "$(date '+%H:%M:%S') match $mj" >> $LOG
    python3 - <<PY
import json,sys
try:
    j=json.loads('''$mj''')
except Exception:
    sys.exit(0)
m=j.get("match")
if m is not None and float(m)<0.55 and int(j.get("occupied") or 0)>400:
    open("/data/swarm/robot-swarm-brain/maps/lidar/house_run/smear_watch.reason","w").write("live scan/map match %.3f < 0.55 with occ=%s (possible smear)\n"%(float(m), j.get("occupied")))
    print("HALT match")
    sys.exit(2)
sys.exit(0)
PY
    if [ $? -eq 2 ]; then
      halt "$(cat $H/smear_watch.reason 2>/dev/null)"
      exit 2
    fi
  fi
  sleep 5
done
say "smear_watch exit"
