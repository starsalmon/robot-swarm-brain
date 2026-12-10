#!/usr/bin/env python3
import json,time,os,csv,math
R="/data/swarm/robot-swarm-brain/maps/lidar/house_run"
d=json.load(open(R+"/live.json"))
age=time.time()-os.stat(R+"/live.json").st_mtime
p=d.get("pose") or {}; m=d.get("map") or {}; a=d.get("ages") or {}
print("live_age=%.1fs go=%s state=%s why=%s v=%.3f w=%.3f batt=%s"%(age,d.get("go"),d.get("state"),d.get("why"),d.get("beh_v") or 0,d.get("beh_w") or 0,d.get("batt")))
print("pose=%.3f,%.3f yaw=%.1f occ=%s free=%s size=%s"%(p.get("x") or 0,p.get("y") or 0,p.get("yaw_deg") or 0,m.get("occ"),m.get("free"),m.get("size_m")))
print("ages front=%.2f scan=%.2f map=%.2f batt=%.2f"%(a.get("front") or -1,a.get("scan") or -1,a.get("map") or -1,a.get("batt") or -1))
rows=[]
path=R+"/track_20261114_run3.csv"
if os.path.exists(path):
    for r in csv.reader(open(path)):
        if len(r)>=8 and r[2] not in ("None",""):
            rows.append(r)
if not rows:
    raise SystemExit
dsum=0; xs=[]; ys=[]; yaws=[]; occs=[]; frees=[]; flips=0
for a,b in zip(rows,rows[1:]):
    s=math.hypot(float(b[2])-float(a[2]), float(b[3])-float(a[3]))
    if s<1: dsum+=s
    xs.append(float(b[2])); ys.append(float(b[3])); yaws.append(float(b[4]))
    if len(yaws)>=2:
        dy=abs(yaws[-1]-yaws[-2]); dy=min(dy,360-dy)
        if dy>90: flips+=1
    if len(b)>13 and b[12] not in ("None",""):
        try:
            occs.append(int(float(b[12]))); frees.append(int(float(b[13])))
        except: pass
now=float(rows[-1][0])
def trav(lim):
    rs=[r for r in rows if now-float(r[0])<=lim]; t=0
    for a,b in zip(rs,rs[1:]):
        s=math.hypot(float(b[2])-float(a[2]), float(b[3])-float(a[3]))
        if s<1: t+=s
    return t
end_still=end_piv=0
for a,b in zip(rows[-2::-1], rows[::-1]):
    s=math.hypot(float(b[2])-float(a[2]), float(b[3])-float(a[3]))
    w=abs(float(b[9])); v=abs(float(b[8]))
    if s<0.05: end_still+=1
    else: break
for a,b in zip(rows[-2::-1], rows[::-1]):
    s=math.hypot(float(b[2])-float(a[2]), float(b[3])-float(a[3]))
    w=abs(float(b[9])); v=abs(float(b[8]))
    if s<0.08 and w>0.05 and v<0.05: end_piv+=1
    else: break
print("track n=%d dist=%.2fm last=%.2f,%.2f yaw=%.1f go=%s v=%.3f w=%.3f"%(len(rows),dsum,xs[-1],ys[-1],yaws[-1],rows[-1][6],float(rows[-1][8]),float(rows[-1][9])))
print("trav60s=%.2fm trav90s=%.2fm end_still=%.0fs end_pivot=%.0fs yaw_flips=%d"%(trav(60),trav(90),end_still*3,end_piv*3,flips))
if occs:
    print("occ %d->%d free %d->%d d_occ=%d d_free=%d"%(occs[0],occs[-1],frees[0],frees[-1],occs[-1]-occs[0],frees[-1]-frees[0]))
    jumps=[(a,b) for a,b in zip(occs,occs[1:]) if abs(b-a)>800]
    if jumps: print("OCC_JUMPS", jumps[-5:])
print("bbox x=%.2f..%.2f y=%.2f..%.2f"%(min(xs),max(xs),min(ys),max(ys)))
try:
    f=json.load(open(R+"/frontier.json")); fa=time.time()-os.stat(R+"/frontier.json").st_mtime
    print("frontier age=%.1f state=%s cells=%s goals=%s visited=%.1f goal=%s path=%s"%(fa,f.get("state"),f.get("n_frontier_cells"),f.get("n_goals"),f.get("visited_m2") or 0,f.get("goal"),f.get("path_m")))
except Exception as e:
    print("frontier",e)
