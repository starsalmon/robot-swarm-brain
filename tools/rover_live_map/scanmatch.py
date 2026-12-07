#!/usr/bin/env python3
"""Match one live lidar scan against a saved map (pgm/yaml) to find / check Rover's pose in that map's frame.

  scanmatch.py BASE [X Y YAW_DEG] [--win M] [--global]   search around a guess (default: whole map) -> JSON pose + score
  scanmatch.py BASE --tf                                   score the current SLAM pose (map->base_link) without searching
Score = fraction of scan returns (< 8 m) landing within 0.10 m of a wall cell of the saved map.
Writes /tmp/scanmatch.json (pose, score, points in map frame) for overlays. Runs inside rover-lidar-slam.
"""
import json, math, sys, time
import numpy as np


def load_map(base):
    meta = {}
    for l in open(base + ".yaml"):
        if ":" in l:
            k, v = l.split(":", 1); meta[k.strip()] = v.strip()
    res = float(meta["resolution"]); org = [float(t) for t in meta["origin"].strip("[]").split(",")]
    raw = open(base + ".pgm", "rb").read(); hdr = raw.split(maxsplit=4); W, H = int(hdr[1]), int(hdr[2])
    px = np.frombuffer(raw[-W * H:], np.uint8).reshape(H, W)[::-1]   # row 0 = lowest y
    return px, res, org[0], org[1]


def dilate(m, r):
    out = m.copy()
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx * dx + dy * dy <= r * r:
                out |= np.roll(np.roll(m, dy, 0), dx, 1)
    return out


def get_scan(tf=False):
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from sensor_msgs.msg import LaserScan
    rclpy.init(); n = Node("gb_scanmatch"); S = {}
    n.create_subscription(LaserScan, "/rover/scan_sync", lambda m: S.setdefault("m", m), qos_profile_sensor_data)
    pose = None
    if tf:
        from tf2_ros import Buffer, TransformListener
        b = Buffer(); TransformListener(b, n)
    t0 = time.time()
    while time.time() - t0 < 15 and ("m" not in S or (tf and pose is None)):
        rclpy.spin_once(n, timeout_sec=0.2)
        if tf and "m" in S and pose is None:
            try:
                t = b.lookup_transform("map", "base_link", rclpy.time.Time()); q = t.transform.rotation
                pose = (t.transform.translation.x, t.transform.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))
            except Exception:
                pass
    m = S.get("m")
    if m is None:
        sys.exit("no /rover/scan_sync")
    r = np.asarray(m.ranges, float); a = m.angle_min + np.arange(len(r)) * m.angle_increment
    ok = np.isfinite(r) & (r > 0.15) & (r < 8.0)
    return np.c_[r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok])], pose


def score_grid(near, res, ox, oy, pts, xs, ys, th):
    """Scores for every (x, y) in xs x ys at heading th."""
    c, s = math.cos(th), math.sin(th)
    px = pts[:, 0] * c - pts[:, 1] * s; py = pts[:, 0] * s + pts[:, 1] * c
    H, W = near.shape
    J = ((xs[:, None, None] + px[None, None, :] - ox) / res).astype(np.int32)   # (nx,1,n)
    I = ((ys[None, :, None] + py[None, None, :] - oy) / res).astype(np.int32)   # (1,ny,n)
    J = np.broadcast_to(J, (len(xs), len(ys), len(px))); I = np.broadcast_to(I, J.shape)
    ok = (I >= 0) & (I < H) & (J >= 0) & (J < W)
    hit = np.zeros(J.shape, bool); hit[ok] = near[I[ok], J[ok]]
    return hit.mean(2)


def search(near, res, ox, oy, pts, cands_xy, yaws):
    best = (-1, 0, 0, 0)
    for th in yaws:
        for xs, ys in cands_xy:
            sc = score_grid(near, res, ox, oy, pts, xs, ys, th)
            k = np.unravel_index(np.argmax(sc), sc.shape)
            if sc[k] > best[0]:
                best = (float(sc[k]), float(xs[k[0]]), float(ys[k[1]]), th)
    return best


def main():
    a = sys.argv[1:]; base = a[0]
    px, res, ox, oy = load_map(base)
    occ = px < 50; free = px > 250
    near = dilate(occ, 2)
    pts, tfpose = get_scan(tf="--tf" in a)
    sub = pts[:: max(1, len(pts) // 200)]
    if "--tf" in a:
        if tfpose is None:
            sys.exit("no map->base_link")
        x, y, th = tfpose
        sc = score_grid(near, res, ox, oy, pts, np.array([x]), np.array([y]), th)[0, 0]
        best = (float(sc), x, y, th)
    else:
        win = float(a[a.index("--win") + 1]) if "--win" in a else 1.0
        nums = [float(v) for v in a[1:] if v.replace(".", "", 1).replace("-", "", 1).isdigit()][:3]
        if len(nums) == 3 and "--global" not in a:
            gx, gy, gth = nums[0], nums[1], math.radians(nums[2])
            xs = np.arange(gx - win, gx + win + 1e-9, 0.05); ys = np.arange(gy - win, gy + win + 1e-9, 0.05)
            yaws = gth + np.radians(np.arange(-30, 30.1, 1.0)); cxy = [(xs, ys)]
        else:   # global: every free cell (0.1 m), 3 deg
            fy, fx = np.nonzero(free[::2, ::2]); xs_all = ox + (fx * 2 + 0.5) * res; ys_all = oy + (fy * 2 + 0.5) * res
            cxy = [(np.array([x]), np.array([y])) for x, y in zip(xs_all, ys_all)]
            yaws = np.radians(np.arange(-180, 180, 3.0))
            # vectorise over candidates instead: evaluate per yaw on the point list
            best = (-1, 0, 0, 0)
            H, W = near.shape
            for th in yaws:
                c, s = math.cos(th), math.sin(th)
                qx = sub[:, 0] * c - sub[:, 1] * s; qy = sub[:, 0] * s + sub[:, 1] * c
                J = ((xs_all[:, None] + qx[None] - ox) / res).astype(np.int32); I = ((ys_all[:, None] + qy[None] - oy) / res).astype(np.int32)
                ok = (I >= 0) & (I < H) & (J >= 0) & (J < W); hit = np.zeros(J.shape, bool); hit[ok] = near[I[ok], J[ok]]
                sc = hit.mean(1); k = int(np.argmax(sc))
                if sc[k] > best[0]: best = (float(sc[k]), float(xs_all[k]), float(ys_all[k]), th)
            gx, gy, gth = best[1], best[2], best[3]; win = 0.3
            xs = np.arange(gx - win, gx + win + 1e-9, 0.05); ys = np.arange(gy - win, gy + win + 1e-9, 0.05)
            yaws = gth + np.radians(np.arange(-6, 6.1, 1.0)); cxy = [(xs, ys)]
        b = search(near, res, ox, oy, sub, cxy, yaws)
        xs = np.arange(b[1] - 0.06, b[1] + 0.061, 0.01); ys = np.arange(b[2] - 0.06, b[2] + 0.061, 0.01)
        best = search(near, res, ox, oy, pts, [(xs, ys)], b[3] + np.radians(np.arange(-1.5, 1.51, 0.25)))
    sc, x, y, th = best
    c, s = math.cos(th), math.sin(th)
    mp = np.c_[x + pts[:, 0] * c - pts[:, 1] * s, y + pts[:, 0] * s + pts[:, 1] * c]
    out = {"base": base, "x": round(x, 3), "y": round(y, 3), "yaw_deg": round(math.degrees(th), 2), "score": round(sc, 3),
           "n": int(len(pts)), "pts": np.round(mp, 3).tolist()}
    json.dump(out, open("/tmp/scanmatch.json", "w"))
    print(json.dumps({k: v for k, v in out.items() if k != "pts"}))


if __name__ == "__main__":
    main()
