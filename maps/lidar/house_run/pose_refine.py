#!/usr/bin/env python3
"""Local pose grid search against live /map and /rover/scan_sync. Never drives. Prints JSON."""
import json, math, sys, time
import numpy as np
import rclpy
from nav_msgs.msg import OccupancyGrid
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from tf2_ros import Buffer, TransformListener

LIDAR_YAW = -math.pi / 2
WAIT = 12.0

def main():
    rclpy.init()
    n = Node("pose_refine")
    buf = Buffer()
    TransformListener(buf, n)
    got = {"scans": []}
    q = QoSProfile(reliability=ReliabilityPolicy.RELIABLE, durability=DurabilityPolicy.TRANSIENT_LOCAL,
                   history=HistoryPolicy.KEEP_LAST, depth=1)
    n.create_subscription(OccupancyGrid, "/map", lambda m: got.__setitem__("map", m), q)
    n.create_subscription(LaserScan, "/rover/scan_sync", lambda m: got["scans"].append(m), qos_profile_sensor_data)
    t0 = time.time()
    pose = None
    while time.time() - t0 < WAIT:
        rclpy.spin_once(n, timeout_sec=0.1)
        try:
            tf = buf.lookup_transform("map", "base_link", rclpy.time.Time(), Duration(seconds=0.0))
            q_ = tf.transform.rotation
            pose = (tf.transform.translation.x, tf.transform.translation.y,
                    math.atan2(2 * (q_.w * q_.z + q_.x * q_.y), 1 - 2 * (q_.y * q_.y + q_.z * q_.z)))
        except Exception:
            pass
        if "map" in got and pose is not None and len(got["scans"]) >= 10 and time.time() - t0 > 4:
            break
    if "map" not in got or pose is None or not got["scans"]:
        print(json.dumps({"ok": False, "why": "missing map/pose/scan", "pose": pose, "n_scans": len(got["scans"])}))
        return 2
    m = got["map"]
    h, w, res = m.info.height, m.info.width, m.info.resolution
    ox, oy = m.info.origin.position.x, m.info.origin.position.y
    g = np.array(m.data, np.int8).reshape(h, w)
    occ = g >= 50
    pad = 2
    p = np.pad(occ, pad)
    near = np.zeros_like(occ)
    for dy in range(-pad, pad + 1):
        for dx in range(-pad, pad + 1):
            near |= p[pad + dy:pad + dy + h, pad + dx:pad + dx + w]
    known = g >= 0

    # median scan in lidar frame
    pts = []
    for s in got["scans"][-10:]:
        r = np.asarray(s.ranges, float)
        a = s.angle_min + np.arange(r.size) * s.angle_increment + LIDAR_YAW
        ok = np.isfinite(r) & (r > 0.15) & (r < min(6.0, s.range_max))
        pts.append(np.stack([r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], 1))
    # use last scan only for speed + one concatenated
    P = np.concatenate(pts, 0)

    def score(x, y, th):
        c, s_ = math.cos(th), math.sin(th)
        wx = x + P[:, 0] * c - P[:, 1] * s_
        wy = y + P[:, 0] * s_ + P[:, 1] * c
        ix = np.floor((wx - ox) / res).astype(int)
        iy = np.floor((wy - oy) / res).astype(int)
        inb = (ix >= 0) & (iy >= 0) & (ix < w) & (iy < h)
        ix, iy = ix[inb], iy[inb]
        kn = known[iy, ix]
        inside = int(kn.sum())
        hits = int(near[iy, ix][kn].sum()) if inside else 0
        return (hits / max(1, inside), hits, inside, int(inb.sum()))

    cx, cy, cth = pose
    results = []
    # coarse then refine
    for dx in np.arange(-0.40, 0.401, 0.05):
        for dy in np.arange(-0.40, 0.401, 0.05):
            for dth in np.arange(-20, 20.1, 2.0):
                th = cth + math.radians(dth)
                sc, hits, inside, tot = score(cx + dx, cy + dy, th)
                results.append((sc, hits, inside, cx + dx, cy + dy, th, dth, dx, dy))
    results.sort(reverse=True)
    best = results[0]
    # fine around top 5 unique (rounded)
    seeds = []
    seen = set()
    for r in results:
        key = (round(r[3], 2), round(r[4], 2), round(math.degrees(r[5])))
        if key in seen:
            continue
        seen.add(key)
        seeds.append(r)
        if len(seeds) >= 8:
            break
    fine = list(results)
    for sc0, hits0, inside0, x0, y0, th0, dth0, dx0, dy0 in seeds:
        for dx in np.arange(-0.06, 0.061, 0.02):
            for dy in np.arange(-0.06, 0.061, 0.02):
                for dth in np.arange(-2.0, 2.01, 0.5):
                    th = th0 + math.radians(dth)
                    sc, hits, inside, tot = score(x0 + dx, y0 + dy, th)
                    fine.append((sc, hits, inside, x0 + dx, y0 + dy, th, math.degrees(th - cth), x0 + dx - cx, y0 + dy - cy))
    fine.sort(reverse=True)
    def pack(r):
        return {"match": round(r[0], 4), "hits": r[1], "inside": r[2],
                "x": round(r[3], 4), "y": round(r[4], 4), "theta": round(r[5], 5),
                "yaw_deg": round(math.degrees(r[5]), 2),
                "dth_deg": round(r[6], 2), "dx": round(r[7], 3), "dy": round(r[8], 3)}
    cur = score(*pose)
    out = {
        "ok": fine[0][0] >= 0.9,
        "current": {"match": round(cur[0], 4), "hits": cur[1], "inside": cur[2],
                    "x": round(pose[0], 4), "y": round(pose[1], 4), "theta": round(pose[2], 5),
                    "yaw_deg": round(math.degrees(pose[2]), 2)},
        "best": pack(fine[0]),
        "top5": [pack(r) for r in fine[:5]],
        "n_scans": len(got["scans"]),
        "map_size_m": [round(w * res, 2), round(h * res, 2)],
    }
    print(json.dumps(out))
    n.destroy_node(); rclpy.shutdown()
    return 0 if out["ok"] else 1

if __name__ == "__main__":
    raise SystemExit(main())
