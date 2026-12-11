#!/usr/bin/env python3
"""Per-board link log for runs (inside rover-lidar-slam): one JSON line per second to /tmp/linklog.jsonl.
drive board (T-Display): bssid/rssi/ch/wdisc (Wi-Fi disconnects)/wrsn (last disconnect reason)/up/lost/fail (micro-ROS sessions)/ring_l8_age
from /rover/drive_diag part=h (+ age of the last diag), ProS3: /rover/tof/wifi [rssi, ant, ch, disc, uros_up, uros_lost, tx, bssid] (+ age),
cam (192.168.3.130): rssi/bssid/ch/wdisc/wreason from GET /status, plus stream_clients (MJPEG viewers on :81, from any host),
frames (frame counter), reset_reason (esp_reset_reason), heap and uptime; "conn" = TCP connections this host holds to the cam
(:81 stream, :80 HTTP) from /proc/net/tcp (host network), so stream_clients - conn.s81 = viewers on other hosts (HA, phones).
Usage: linklog.py [out.jsonl] (default /tmp/linklog.jsonl).
Also frame ages (L8 cols, scan, imu max gap, wheel ticks) and the map pose from /tmp/mpose.json."""
import json, re, socket, struct, sys, threading, time, urllib.request
CAM_IP = "192.168.3.130"
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from rosidl_runtime_py.utilities import get_message
rclpy.init(); n = Node("gb_linklog"); mono = time.monotonic
S = {"diag": {}, "diag_t": None, "pros3": None, "pros3_t": None, "cam": {}, "cam_t": None}; last = {}; gap = {"imu": 0.0}; cnt = {}
def stamp(k):
    def f(_m):
        t = mono()
        if k in last and k == "imu": gap["imu"] = max(gap["imu"], t - last[k])
        last[k] = t; cnt[k] = cnt.get(k, 0) + 1
    return f
def ondiag(m): S["diag"].update({k: v for k, v in re.findall(r"(\w+)=(\S+)", m.data)}); S["diag_t"] = mono()
def onwifi(m): S["pros3"] = [round(float(v), 1) for v in m.data]; S["pros3_t"] = mono()
def sub(topic, typ, cb): n.create_subscription(get_message(typ), topic, cb, qos_profile_sensor_data)
sub("/rover/drive_diag", "std_msgs/msg/String", ondiag)
sub("/rover/tof/wifi", "std_msgs/msg/Float32MultiArray", onwifi)
sub("/rover/tof/l8_cols", "std_msgs/msg/Float32MultiArray", stamp("l8"))
sub("/rover/scan", "sensor_msgs/msg/LaserScan", stamp("scan"))
sub("/rover/imu/stamped", "sensor_msgs/msg/Imu", stamp("imu"))
sub("/rover/wheel/left_ticks", "std_msgs/msg/UInt32", stamp("ticks"))
def cam_poll():
    while True:
        try:
            d = json.load(urllib.request.urlopen("http://192.168.3.130/status", timeout=1.5)); S["cam"] = {k: d.get(k) for k in ("rssi", "bssid", "ch", "wdisc", "wreason", "stream_clients", "frames", "reset_reason", "heap")}; S["cam"]["up"] = d.get("uptime_s"); S["cam_t"] = mono()
        except Exception: pass
        time.sleep(1.0)
def cam_conns():
    """Established TCP connections from this host to the camera, by remote port (/proc/net/tcp; the container uses host networking)."""
    want = socket.inet_aton(CAM_IP)[::-1].hex().upper(); out = {"s81": 0, "h80": 0, "other": 0}
    try:
        for ln in open("/proc/net/tcp").read().splitlines()[1:]:
            c = ln.split()
            ip, port = c[2].split(":")
            if ip == want and c[3] == "01":
                port = int(port, 16); out["s81" if port == 81 else "h80" if port == 80 else "other"] += 1
    except Exception: pass
    return out
threading.Thread(target=cam_poll, daemon=True).start()
f = open(sys.argv[1] if len(sys.argv) > 1 else "/tmp/linklog.jsonl", "a")
def age(t): return None if t is None else round(mono() - t, 2)
def tick():
    try: p = json.load(open("/tmp/mpose.json"))
    except Exception: p = {}
    d = S["diag"]; w = S["pros3"]
    rec = {"t": round(time.time(), 1), "x": round(p.get("x", float("nan")), 2), "y": round(p.get("y", float("nan")), 2),
           "drive": {k: d.get(k) for k in ("bssid", "rssi", "ch", "wdisc", "wrsn", "up", "lost", "fail", "ring_l8_age")}, "drive_age": age(S["diag_t"]),
           "pros3": None if w is None else dict(zip(("rssi", "ant", "ch", "disc", "uros_up", "uros_lost", "tx", "bssid"), w)), "pros3_age": age(S["pros3_t"]),
           "cam": S["cam"], "cam_age": age(S["cam_t"]), "conn": cam_conns(),
           "l8_age": age(last.get("l8")), "scan_age": age(last.get("scan")), "ticks_age": age(last.get("ticks")), "imu_age": age(last.get("imu")),
           "imu_gap": round(max(gap["imu"], mono() - last["imu"]) if "imu" in last else -1, 2), "imu_n": cnt.pop("imu", 0), "l8_n": cnt.pop("l8", 0), "scan_n": cnt.pop("scan", 0)}
    gap["imu"] = 0.0; f.write(json.dumps(rec) + "\n"); f.flush()
n.create_timer(1.0, tick); rclpy.spin(n)
