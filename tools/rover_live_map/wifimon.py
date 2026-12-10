#!/usr/bin/env python3
"""Wi-Fi / IMU monitor for runs (inside rover-lidar-slam): one JSON line per second to /tmp/wifimon.jsonl.
Fields: t, bssid, ch, rssi, wdisc (Wi-Fi disconnects), wrsn (last disconnect reason), up/lost (micro-ROS sessions), imu_n (samples that second), imu_gap (max gap s), x, y (map pose)."""
import json, time, re, rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from std_msgs.msg import String
rclpy.init(); n = Node("gb_wifimon"); S = {"d": {}, "imu": [], "last": None, "gap": 0.0}
KEYS = ("bssid", "ch", "rssi", "wdisc", "wrsn", "up", "lost")
def ondiag(m):
    S["d"].update({k: v for k, v in re.findall(r"(\w+)=(\S+)", m.data) if k in KEYS}); S["diag_t"] = time.monotonic()  # merge part=h / part=d
def onimu(m):
    t = time.monotonic()
    if t - S["diag_t"] > 5:   # micro-ROS publisher (re)created after us (agent restart / board reboot) can leave us unmatched: resubscribe
        n.destroy_subscription(S["sub"]); S["sub"] = n.create_subscription(String, "/rover/drive_diag", ondiag, qos_profile_sensor_data)
        S["diag_t"] = t; S["d"] = {}
    if S["last"] is not None: S["gap"] = max(S["gap"], t - S["last"])
    S["last"] = t; S["imu"].append(t)
S["sub"] = n.create_subscription(String, "/rover/drive_diag", ondiag, qos_profile_sensor_data); S["diag_t"] = time.monotonic()
n.create_subscription(Imu, "/rover/imu/stamped", onimu, qos_profile_sensor_data)
f = open("/tmp/wifimon.jsonl", "a")
def tick():
    t = time.monotonic()
    if S["last"] is not None: S["gap"] = max(S["gap"], t - S["last"])
    try: p = json.load(open("/tmp/mpose.json"))
    except Exception: p = {}
    rec = {"t": round(time.time(), 1), **S["d"], "imu_n": len(S["imu"]), "imu_gap": round(S["gap"], 2),
           "x": round(p.get("x", float("nan")), 2), "y": round(p.get("y", float("nan")), 2)}
    f.write(json.dumps(rec) + "\n"); f.flush(); S["imu"] = []; S["gap"] = 0.0
n.create_timer(1.0, tick); rclpy.spin(n)
