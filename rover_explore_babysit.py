#!/usr/bin/env python3
"""Babysit a local-explore floor test: press software Go (/rover/button) only if allow_drive is on and Go is off,
watch status, E-stop (/rover/button_event 3) at the end or on anything odd. Never writes /fleet/allow_drive.
Usage: python3 rover_explore_babysit.py SECONDS"""
import json, math, sys, time
import rclpy
from rclpy.node import Node
from std_msgs.msg import Bool, String, UInt8, Float32MultiArray
from sensor_msgs.msg import Range
from rclpy.qos import qos_profile_sensor_data

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
rclpy.init(); n = Node("rover_explore_babysit")
st = {}; bumps = []; said = []
n.create_subscription(String, "/rover/behaviour/status", lambda m: st.update(json.loads(m.data), _t=time.time()), 10)
n.create_subscription(Bool, "/rover/bump", lambda m: m.data and bumps.append(time.time()), 10)
n.create_subscription(Bool, "/rover/stall", lambda m: m.data and bumps.append(time.time()), 10)
n.create_subscription(String, "/rover/speech/said", lambda m: said.append((time.strftime("%H:%M:%S"), m.data)), 10)
# front sensor dropout watch: last message time + value per topic, and the Pro S3 /rover/tof/status array
fs = {}; tstat = {}
n.create_subscription(Float32MultiArray, "/rover/tof/l8_cols", lambda m: fs.__setitem__("l8_cols", (time.time(), [round(x, 2) for x in m.data])), qos_profile_sensor_data)
for nm in ("front", "front_left", "front_right"):
    n.create_subscription(Range, f"/rover/tof/{nm}", lambda m, nm=nm: fs.__setitem__(nm, (time.time(), round(m.range, 3))), qos_profile_sensor_data)
n.create_subscription(Float32MultiArray, "/rover/tof/status", lambda m: tstat.update(t=time.time(), d=list(m.data)), qos_profile_sensor_data)
pb = n.create_publisher(Bool, "/rover/button", 10); pe = n.create_publisher(UInt8, "/rover/button_event", 10)
def spin(sec):
    t = time.time()
    while time.time() - t < sec: rclpy.spin_once(n, timeout_sec=0.05)
def estop(why):
    for _ in range(5):
        m = UInt8(); m.data = 3; pe.publish(m); spin(0.2)
    print(f"STOP sent: {why}", flush=True)
spin(3.0)
if not st: print("no status"); sys.exit(1)
if not st.get("allow"): print("allow_drive is OFF -> not starting"); sys.exit(2)
if st.get("explore_mode") != "local": print("explore mode not local"); sys.exit(3)
if st.get("go"): print("Go already on?"); sys.exit(4)
b = Bool(); b.data = True; pb.publish(b); spin(1.0)
if not st.get("go"): pb.publish(b); spin(1.0)
print("GO on" if st.get("go") else "Go did not come on", flush=True)
t0 = time.time(); hist = []; path = 0.0; last = None; yawsum = 0.0; lastyaw = None; why = ""; reason = "time up"; whys = []
while time.time() - t0 < DUR:
    spin(0.5); now = time.time()
    if now - st.get("_t", 0) > 3: reason = "status stale"; break
    if not st.get("go"): reason = "Go dropped (" + str(st.get("why"))[:80] + ")"; break
    ex = st.get("explore") or {}; p = ex.get("pose")
    if p:
        if last: path += math.hypot(p[0] - last[0], p[1] - last[1])
        if lastyaw is not None: yawsum += abs(((p[2] - lastyaw) + 180) % 360 - 180)
        last, lastyaw = p, p[2]; hist.append((now, p[0], p[1], yawsum))
    w = ex.get("why", "")
    if w != why: why = w; whys.append(w); print(f"{now - t0:5.1f}s pose={p} v={st.get('v')} w={st.get('w')} | {w}", flush=True)
    rec = [h for h in hist if now - h[0] <= 30]
    if now - t0 > 30 and rec:
        disp = max(math.hypot(h[1] - rec[-1][1], h[2] - rec[-1][2]) for h in rec); turned = rec[-1][3] - rec[0][3]
        if turned > 720 and disp < 0.5: reason = f"circling: {turned:.0f} deg in 30 s, {disp:.2f} m"; break
        if disp < 0.12 and now - t0 > 40: reason = f"no progress: {disp:.2f} m in 30 s"; break
    if len([b for b in bumps if now - b < 30]) >= 3: reason = "3 bumps/stalls in 30 s"; break
    stale = {k: (round(now - v[0], 1), v[1]) for k, v in fs.items() if now - v[0] > 1.5}
    missing = [k for k in ("l8_cols", "front", "front_left", "front_right") if k not in fs]
    if stale or (missing and now - t0 > 3):
        reason = f"front sensor dropout at {time.strftime('%H:%M:%S')}: stale(age s, last value)={stale} missing={missing} tof_status={tstat.get('d')} (age {round(now - tstat.get('t', 0), 1)} s)"; break
estop(reason)
spin(2.0)
print(json.dumps(dict(reason=reason, secs=round(time.time() - t0), path_m=round(path, 2), turned_deg=round(yawsum), bumps=len(bumps),
                      said=said, final=dict(go=st.get("go"), v=st.get("v"), w=st.get("w"), allow=st.get("allow"), why=st.get("why")))), flush=True)
n.destroy_node(); rclpy.shutdown()
