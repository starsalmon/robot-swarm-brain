#!/usr/bin/env python3
"""Wall-doubling score for occupancy maps (pgm/yaml). usage: mapscore.py MAP[.yaml] ...
Maps are brought to a 0.05 m grid (any occupied sub-cell -> occupied). For every wall cell the local wall
direction comes from the structure tensor; along the wall normal we look 0.10-0.35 m to both sides.
  double_frac: share of wall cells with a second, parallel wall cell there and a non-wall cell between
               (a doubled/ghost wall; real 10-35 cm features add a floor that is the same for A and B)
  thick_cm:    mean wall thickness along the normal
  wall_per_free: wall cells per free cell (ghost walls add wall area for the same explored floor)"""
import sys, re, math, json
import numpy as np, cv2
def load(p):
    p = p[:-5] if p.endswith('.yaml') else p
    y = open(p + '.yaml').read(); res = float(re.search(r'resolution:\s*([\d.]+)', y).group(1))
    a = cv2.imread(p + '.pgm', cv2.IMREAD_UNCHANGED)
    occ = a < 100; free = a > 230
    if abs(res - 0.025) < 1e-4:
        H, W = (a.shape[0] // 2) * 2, (a.shape[1] // 2) * 2
        o = occ[:H, :W].reshape(H // 2, 2, W // 2, 2).any((1, 3)); f = free[:H, :W].reshape(H // 2, 2, W // 2, 2).sum((1, 3)) >= 2
        occ, free, res = o, f & ~o, 0.05
    return occ, free, res
def score(occ, free):
    o = occ.astype(np.float32)
    gx = cv2.Sobel(o, cv2.CV_32F, 1, 0, ksize=3); gy = cv2.Sobel(o, cv2.CV_32F, 0, 1, ksize=3)
    Jxx = cv2.GaussianBlur(gx * gx, (0, 0), 1.5); Jyy = cv2.GaussianBlur(gy * gy, (0, 0), 1.5); Jxy = cv2.GaussianBlur(gx * gy, (0, 0), 1.5)
    ang = 0.5 * np.arctan2(2 * Jxy, Jxx - Jyy)          # dominant gradient direction = wall normal
    coh = np.sqrt((Jxx - Jyy) ** 2 + 4 * Jxy ** 2) / (Jxx + Jyy + 1e-6)
    ys, xs = np.nonzero(occ & (coh > 0.5)); H, W = occ.shape
    nx, ny = np.cos(ang[ys, xs]), np.sin(ang[ys, xs])
    dbl = np.zeros(len(ys), bool); thick = np.zeros(len(ys))
    for sgn in (1, -1):
        gap = np.zeros(len(ys), bool)
        for k in range(1, 8):
            px = np.clip(np.round(xs + sgn * k * nx).astype(int), 0, W - 1); py = np.clip(np.round(ys + sgn * k * ny).astype(int), 0, H - 1)
            v = occ[py, px]
            if k >= 2: dbl |= gap & v
            gap |= ~v
    for sgn in (1, -1):
        run = np.ones(len(ys), bool)
        for k in range(1, 8):
            px = np.clip(np.round(xs + sgn * k * nx).astype(int), 0, W - 1); py = np.clip(np.round(ys + sgn * k * ny).astype(int), 0, H - 1)
            run &= occ[py, px]; thick += run
    return {'wall_cells': int(occ.sum()), 'free_cells': int(free.sum()), 'wall_per_free': round(float(occ.sum() / max(free.sum(), 1)), 4),
            'double_frac': round(float(dbl.mean()), 4), 'thick_cm': round(float((thick.mean() + 1) * 5), 1)}
if __name__ == '__main__':
    out = {}
    for p in sys.argv[1:]:
        occ, free, res = load(p); out[p] = score(occ, free); print(p, json.dumps(out[p]))
