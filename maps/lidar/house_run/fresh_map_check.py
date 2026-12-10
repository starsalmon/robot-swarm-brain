#!/usr/bin/env python3
import json, time
import rclpy
from rclpy.node import Node
from nav_msgs.msg import OccupancyGrid

rclpy.init()
n = Node("fresh_map_check")
box = {"got": False}

def cb(m):
    w, h = m.info.width, m.info.height
    res = m.info.resolution
    data = m.data
    occ = sum(1 for v in data if v >= 65)
    free = sum(1 for v in data if 0 <= v < 40)
    print(json.dumps({
        "w": w, "h": h, "res": res,
        "size_m": [round(w * res, 2), round(h * res, 2)],
        "occ": occ, "free": free,
        "origin": [m.info.origin.position.x, m.info.origin.position.y],
    }))
    box["got"] = True

n.create_subscription(OccupancyGrid, "/map", cb, 10)
t0 = time.time()
while time.time() - t0 < 12 and not box["got"]:
    rclpy.spin_once(n, timeout_sec=0.2)
if not box["got"]:
    print(json.dumps({"ok": False, "why": "no /map after restart"}))
n.destroy_node()
rclpy.shutdown()
