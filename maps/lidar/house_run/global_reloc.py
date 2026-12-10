#!/usr/bin/env python3
"""Global+local scan-to-map pose search against a saved PGM. Never drives. Prints JSON."""
import json, math, sys, time
import numpy as np
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import LaserScan

base = sys.argv[1] if len(sys.argv) > 1 else "/maps/lidar/house_run3_20261114_1522"
NEED = float(sys.argv[2]) if len(sys.argv) > 2 else 0.9
LIDAR_YAW = -math.pi / 2
WAIT = 16.0

def load_pgm(p):
    b = open(p, "rb").read(); parts = []; i = 0
    while len(parts) < 4:
        while b[i:i+1].isspace(): i += 1
        if b[i:i+1] == b"#":
            while b[i:i+1] != b"\n": i += 1
            continue
        j = i
        while not b[j:j+1].isspace(): j += 1
        parts.append(b[i:j]); i = j
    w, h = int(parts[1]), int(parts[2]); i += 1
    return np.frombuffer(b[i:i+w*h], np.uint8).reshape(h, w)

def main():
    y = {}
    for ln in open(base + ".yaml"):
        if ":" in ln:
            k, v = ln.split(":", 1); y[k.strip()] = v.strip()
    res = float(y["resolution"])
    ox, oy = [float(v) for v in y["origin"].strip("[]").split(",")[:2]]
    img = load_pgm(base + ".pgm")
    # ROS origin is lower-left; PGM row 0 is top
    g = np.flipud(img)
    occ = g < 50
    known = g != 205  # trinary unknown often 205; also treat mid-grey
    # occupancy grids saved as 0=occ, 254=free, 205=unk typically... ROS map_saver: 0 occ, 254 free, 205 unk
    # But some are 0 free 255 occ? map_saver: occupied black (0), free white (254), unknown (205)
    # g < 50 is occupied. known = not unknown. Unknown is around 205.
    known = (g < 50) | (g > 250)
    pad = 2
    p = np.pad(occ, pad)
    near = np.zeros_like(occ)
    for dy in range(-pad, pad + 1):
        for dx in range(-pad, pad + 1):
            near |= p[pad+dy:pad+dy+occ.shape[0], pad+dx:pad+dx+occ.shape[1]]
    free = g > 250
    H, W = occ.shape

    rclpy.init()
    n = Node("global_reloc")
    scans = []
    n.create_subscription(LaserScan, "/rover/scan_sync", lambda m: scans.append(m), qos_profile_sensor_data)
    t0 = time.time()
    while time.time() - t0 < WAIT and len(scans) < 16:
        rclpy.spin_once(n, timeout_sec=0.2)
    if len(scans) < 4:
        # fallback to /rover/scan
        n.create_subscription(LaserScan, "/rover/scan", lambda m: scans.append(m), qos_profile_sensor_data)
        t1 = time.time()
        while time.time() - t1 < 10 and len(scans) < 12:
            rclpy.spin_once(n, timeout_sec=0.2)
    if not scans:
        print(json.dumps({"ok": False, "why": "no scan"})); return 2

    # robust binned endpoints in lidar frame
    ang, rng = [], []
    for s in scans[-12:]:
        r = np.asarray(s.ranges, float)
        a = s.angle_min + np.arange(r.size) * s.angle_increment + LIDAR_YAW
        ok = np.isfinite(r) & (r > 0.15) & (r < min(6.0, s.range_max))
        ang.append(a[ok]); rng.append(r[ok])
    ang = np.concatenate(ang); rng = np.concatenate(rng)
    bins = np.round(np.degrees(ang) % 360).astype(int) % 360
    A, Rr = [], []
    for b in np.unique(bins):
        A.append(math.radians(float(b)))
        Rr.append(float(np.median(rng[bins == b])))
    A = np.array(A); Rr = np.array(Rr)
    P = np.stack([Rr * np.cos(A), Rr * np.sin(A)], 1)  # lidar/base frame after LIDAR_YAW

    def score_batch(xs, ys, th):
        c, s_ = math.cos(th), math.sin(th)
        wx = xs[:, None] + P[None, :, 0] * c - P[None, :, 1] * s_
        wy = ys[:, None] + P[None, :, 0] * s_ + P[None, :, 1] * c
        ix = np.floor((wx - ox) / res).astype(int)
        iy = np.floor((wy - oy) / res).astype(int)
        inb = (ix >= 0) & (iy >= 0) & (ix < W) & (iy < H)
        # count hits / known per pose
        M = xs.size
        hits = np.zeros(M, np.int32)
        inside = np.zeros(M, np.int32)
        for i in range(M):
            m = inb[i]
            if not np.any(m):
                continue
            ixi, iyi = ix[i, m], iy[i, m]
            kn = known[iyi, ixi]
            inside[i] = int(kn.sum())
            if inside[i]:
                hits[i] = int(near[iyi, ixi][kn].sum())
        sc = hits / np.maximum(1, inside)
        return sc, hits, inside

    # candidate positions: free cells, clearance 2, stride 0.20 m
    erode = free.copy()
    e = np.pad(occ | ~known, 2, constant_values=True)
    for dy in range(-2, 3):
        for dx in range(-2, 3):
            erode &= ~e[2+dy:2+dy+H, 2+dx:2+dx+W]
    stride = max(1, int(round(0.20 / res)))
    yy, xx = np.nonzero(erode)
    yy, xx = yy[::stride], xx[::stride]
    xs = ox + (xx + 0.5) * res
    ys = oy + (yy + 0.5) * res
    # coarse headings
    thetas = np.deg2rad(np.arange(0, 360, 10))
    best = []  # (score, hits, inside, x, y, th)
    t_search = time.time()
    for th in thetas:
        sc, hits, inside = score_batch(xs, ys, th)
        ok = inside >= 80
        if not np.any(ok):
            continue
        idx = np.where(ok)[0]
        # keep local top
        order = idx[np.argsort(sc[idx])[::-1][:8]]
        for i in order:
            best.append((float(sc[i]), int(hits[i]), int(inside[i]), float(xs[i]), float(ys[i]), float(th)))
    best.sort(reverse=True)
    # unique-ish seeds
    seeds = []
    seen = set()
    for r in best:
        key = (round(r[3], 1), round(r[4], 1), round(math.degrees(r[5]) / 10) * 10)
        if key in seen:
            continue
        seen.add(key)
        seeds.append(r)
        if len(seeds) >= 12:
            break
    fine = list(best[:20])
    for sc0, h0, in0, x0, y0, th0 in seeds:
        dxs = np.arange(-0.20, 0.201, 0.05)
        dys = np.arange(-0.20, 0.201, 0.05)
        gx, gy = np.meshgrid(dxs, dys)
        xs2 = (x0 + gx).ravel(); ys2 = (y0 + gy).ravel()
        for dth in np.arange(-8, 8.1, 2.0):
            th = th0 + math.radians(dth)
            sc, hits, inside = score_batch(xs2, ys2, th)
            ok = inside >= 80
            if not np.any(ok):
                continue
            i = int(np.where(ok)[0][np.argmax(sc[ok])])
            fine.append((float(sc[i]), int(hits[i]), int(inside[i]), float(xs2[i]), float(ys2[i]), float(th)))
    # even finer around overall best
    fine.sort(reverse=True)
    if fine:
        x0, y0, th0 = fine[0][3], fine[0][4], fine[0][5]
        dxs = np.arange(-0.06, 0.061, 0.02)
        dys = np.arange(-0.06, 0.061, 0.02)
        gx, gy = np.meshgrid(dxs, dys)
        xs2 = (x0 + gx).ravel(); ys2 = (y0 + gy).ravel()
        for dth in np.arange(-2.0, 2.01, 0.5):
            th = th0 + math.radians(dth)
            sc, hits, inside = score_batch(xs2, ys2, th)
            ok = inside >= 80
            if not np.any(ok):
                continue
            i = int(np.where(ok)[0][np.argmax(sc[ok])])
            fine.append((float(sc[i]), int(hits[i]), int(inside[i]), float(xs2[i]), float(ys2[i]), float(th)))
    fine.sort(reverse=True)
    def pack(r):
        return {"match": round(r[0], 4), "hits": r[1], "inside": r[2],
                "x": round(r[3], 4), "y": round(r[4], 4), "theta": round(r[5], 5),
                "yaw_deg": round(math.degrees(r[5]), 2)}
    out = {
        "ok": bool(fine and fine[0][0] >= NEED and fine[0][2] >= 100),
        "need": NEED,
        "n_scans": len(scans),
        "n_endpoints": int(P.shape[0]),
        "n_coarse_pos": int(xs.size),
        "search_s": round(time.time() - t_search, 2),
        "map": base,
        "best": pack(fine[0]) if fine else None,
        "top5": [pack(r) for r in fine[:5]] if fine else [],
    }
    if not fine:
        out["why"] = "no scored poses"
    elif not out["ok"]:
        out["why"] = f"best match {fine[0][0]:.3f} < {NEED} (inside={fine[0][2]})"
    else:
        out["why"] = "scan agrees with saved map"
    print(json.dumps(out))
    n.destroy_node(); rclpy.shutdown()
    return 0 if out["ok"] else 1

if __name__ == "__main__":
    raise SystemExit(main())
