#!/usr/bin/env python3
"""Dump /map once to /logs/pilot/map.pgm + map.json, plus map->base_link pose if tf has it."""
import json, time, rclpy
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
import tf2_ros
rclpy.init(); n = Node("map_dump")
q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
got = {}
n.create_subscription(OccupancyGrid, "/map", lambda m: got.setdefault("m", m), q)
buf = tf2_ros.Buffer(); tl = tf2_ros.TransformListener(buf, n)
t0 = time.time()
while time.time() - t0 < 8 and "m" not in got: rclpy.spin_once(n, timeout_sec=0.2)
pose = None
t1 = time.time()
while time.time() - t1 < 3:
    rclpy.spin_once(n, timeout_sec=0.1)
    try:
        tr = buf.lookup_transform("map", "base_link", rclpy.time.Time()); t = tr.transform
        import math
        yaw = math.atan2(2 * (t.rotation.w * t.rotation.z), 1 - 2 * t.rotation.z ** 2)
        pose = [t.translation.x, t.translation.y, math.degrees(yaw)]; break
    except Exception: pass
m = got.get("m")
if m is None: print("no map"); raise SystemExit
w, h = m.info.width, m.info.height
px = bytes(205 if v < 0 else (254 if v < 25 else (0 if v > 65 else 128)) for v in m.data)
with open("/logs/pilot/map.pgm", "wb") as f: f.write(f"P5 {w} {h} 255\n".encode() + px)
json.dump(dict(w=w, h=h, res=m.info.resolution, ox=m.info.origin.position.x, oy=m.info.origin.position.y, pose=pose), open("/logs/pilot/map.json", "w"))
print(json.dumps(dict(w=w, h=h, res=m.info.resolution, ox=m.info.origin.position.x, oy=m.info.origin.position.y, pose=pose)))
