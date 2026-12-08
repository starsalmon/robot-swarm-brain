#!/usr/bin/env python3
"""Align a local map into a base map's frame and grade the overlap. Runs in rover-lidar-slam (names under /maps/lidar).
usage: map_align.py BASE LOCAL "RX RY RYAW" "FX FY FYAW" OUT_PREFIX [--zone "x0 x1 y0 y1"]
R* = Rover pose on BASE, F* = same instant in LOCAL (initial guess); refined by 2-D ICP on wall cells.
Prints JSON: transform, wall agreement (share of LOCAL wall cells within 10 cm of a BASE wall) overall and inside --zone
(the overlap you trust, e.g. the hall), and writes OUT_PREFIX_overlay.png (black both, red BASE only, blue LOCAL only)
plus OUT_PREFIX_T.json."""
import json, math, sys
import numpy as np, yaml
from PIL import Image
L = "/maps/lidar/"
def load(n):
    y = yaml.safe_load(open(L + n + ".yaml")); im = np.array(Image.open(L + n + ".pgm"))
    return im, y["resolution"], y["origin"]
def walls_xy(im, res, o):
    r, c = np.nonzero(im < 100); H = im.shape[0]
    return np.c_[o[0] + (c + .5) * res, o[1] + (H - r - .5) * res]
def tf(p, t): c, s = math.cos(t[2]), math.sin(t[2]); return np.c_[c * p[:, 0] - s * p[:, 1] + t[0], s * p[:, 0] + c * p[:, 1] + t[1]]
a = sys.argv[1:]; base, loc, rp, fp, out = a[0], a[1], [float(v) for v in a[2].split()], [float(v) for v in a[3].split()], a[4]
zone = [float(v) for v in a[a.index("--zone") + 1].split()] if "--zone" in a else None
B, rb, ob = load(base); Lm, rl, ol = load(loc)
bw = walls_xy(B, rb, ob); lw = walls_xy(Lm, rl, ol)
# initial guess: p_base = Rot(ryaw - fyaw)(p_loc - f) + r
th = math.radians(rp[2] - fp[2]); c, s = math.cos(th), math.sin(th)
t0 = [rp[0] - (c * fp[0] - s * fp[1]), rp[1] - (s * fp[0] + c * fp[1]), th]
H, W = B.shape; occ = B < 100
def lookup(p):   # nearest BASE wall cell for each point (numpy only, chunked brute force)
    d = np.empty(len(p)); q = np.empty((len(p), 2))
    for k in range(0, len(p), 512):
        c = p[k:k + 512]; dd = ((c[:, None, :] - bw[None, :, :]) ** 2).sum(-1); j = dd.argmin(1)
        d[k:k + 512] = np.sqrt(dd[np.arange(len(c)), j]); q[k:k + 512] = bw[j]
    return d, q
def inzone(p): return np.ones(len(p), bool) if zone is None else (p[:, 0] > zone[0]) & (p[:, 0] < zone[1]) & (p[:, 1] > zone[2]) & (p[:, 1] < zone[3])
t = list(t0)
for it in range(40):   # point-to-point ICP on the trusted zone, trimmed at 0.3 m
    p = tf(lw, t); d, q = lookup(p); m = (d < (0.3 if it < 20 else 0.15)) & inzone(p)
    if m.sum() < 50: break
    P, Q = p[m], q[m]; pc, qc = P.mean(0), Q.mean(0)
    Hm = (P - pc).T @ (Q - qc); dth = math.atan2(Hm[0, 1] - Hm[1, 0], Hm[0, 0] + Hm[1, 1])
    cc, ss = math.cos(dth), math.sin(dth); rot = lambda v: np.array([cc * v[0] - ss * v[1], ss * v[0] + cc * v[1]])
    dtr = qc - rot(pc)
    # compose: new = (dth, dtr) o t
    nx0 = rot(np.array([t[0], t[1]])) + dtr; t = [nx0[0], nx0[1], t[2] + dth]
p = tf(lw, t); d, _ = lookup(p); z = inzone(p)
res = {"T": [round(t[0], 3), round(t[1], 3), round(math.degrees(t[2]), 2)], "T0": [round(t0[0], 3), round(t0[1], 3), round(math.degrees(t0[2]), 2)],
       "within10_all": round(float((d < 0.10).mean()), 3), "n_all": int(len(d)),
       "within10_zone": round(float((d[z] < 0.10).mean()), 3) if z.any() else None, "n_zone": int(z.sum()),
       "median_zone_m": round(float(np.median(d[z])), 3) if z.any() else None}
json.dump(res, open(L + out + "_T.json", "w")); print(json.dumps(res))
# overlay in BASE frame
img = np.full((H, W, 3), 255, np.uint8); img[B == 205] = (200, 200, 200)
lp = np.zeros_like(occ); cx = ((p[:, 0] - ob[0]) / rb).astype(int); cy = (H - 1 - ((p[:, 1] - ob[1]) / rb)).astype(int)
ok = (cx >= 0) & (cx < W) & (cy >= 0) & (cy < H); lp[cy[ok], cx[ok]] = True
img[occ & ~lp] = (220, 0, 0); img[lp & ~occ] = (0, 90, 255); img[lp & occ] = (0, 0, 0)
if zone:
    for xx in (zone[0], zone[1]):
        c_ = int((xx - ob[0]) / rb)
        if 0 <= c_ < W: img[::3, c_] = (0, 160, 0)
    for yy in (zone[2], zone[3]):
        r_ = int(H - 1 - (yy - ob[1]) / rb)
        if 0 <= r_ < H: img[r_, ::3] = (0, 160, 0)
Image.fromarray(img).resize((W * 2, H * 2), Image.NEAREST).save(L + out + "_overlay.png")
# --merge "x0 x1 y0 y1" NAME: write NAME.pgm/.yaml = BASE grid with the LOCAL map (moved by T) replacing BASE inside that
# box wherever LOCAL is known. Occupancy grid only (no posegraph): BASE itself is never modified.
if "--merge" in a:
    mz = [float(v) for v in a[a.index("--merge") + 1].split()]; name = a[a.index("--merge") + 2]
    rows, cols = np.indices(B.shape)
    X = ob[0] + (cols + .5) * rb; Y = ob[1] + (H - rows - .5) * rb
    inb = (X > mz[0]) & (X < mz[1]) & (Y > mz[2]) & (Y < mz[3])
    c, s_ = math.cos(-t[2]), math.sin(-t[2]); dx, dy = X - t[0], Y - t[1]
    lx = c * dx - s_ * dy; ly = s_ * dx + c * dy   # BASE point -> LOCAL frame
    Hl, Wl = Lm.shape; lc = ((lx - ol[0]) / rl).astype(int); lr = (Hl - 1 - ((ly - ol[1]) / rl)).astype(int)
    ok = inb & (lc >= 0) & (lc < Wl) & (lr >= 0) & (lr < Hl)
    val = np.full(B.shape, 205, np.uint8); val[ok] = Lm[lr[ok], lc[ok]]
    use = ok & (val != 205); M = B.copy(); M[use] = val[use]
    Image.fromarray(M).save(L + name + ".pgm"); by = yaml.safe_load(open(L + base + ".yaml")); by["image"] = name + ".pgm"
    yaml.safe_dump(by, open(L + name + ".yaml", "w"))
    print(json.dumps({"merged": name, "cells_replaced": int(use.sum()), "box": mz}))
