"""Keep-out (no-go) zones for the rover planners.

A keep-out file is JSON in the map frame: {"zones": [{"name": ..., "poly": [[x, y], ...]}, ...]}.
The SLAM map is never edited; frontier.py and rover_smooth_drive.py treat zone cells as walls.
Used inside the rover-lidar-slam container (copied to /tmp) and by rover_smooth_drive (/opt/fleet).
"""
import json
import numpy as np


def load(path):
    """List of polygons (N x 2 float arrays). Missing/empty path -> []."""
    if not path:
        return []
    try:
        d = json.load(open(path))
    except FileNotFoundError:
        return []
    return [np.asarray(z["poly"], float) for z in d.get("zones", []) if len(z.get("poly", [])) >= 3]


def inside(polys, x, y):
    """Even-odd point-in-polygon test, vectorised over x/y arrays (same shape)."""
    x = np.asarray(x, float); y = np.asarray(y, float); hit = np.zeros(np.broadcast(x, y).shape, bool)
    for P in polys:
        c = np.zeros_like(hit)
        for (x1, y1), (x2, y2) in zip(P, np.roll(P, -1, 0)):
            if y1 == y2:
                continue
            cross = ((y1 > y) != (y2 > y)) & (x < (x2 - x1) * (y - y1) / (y2 - y1) + x1)
            c ^= cross
        hit |= c
    return hit


def mask(polys, shape, ox, oy, res):
    """Boolean grid (rows = y) marking cells whose centres fall in any zone."""
    H, W = shape
    if not polys:
        return np.zeros((H, W), bool)
    xs = ox + (np.arange(W) + 0.5) * res; ys = oy + (np.arange(H) + 0.5) * res
    X, Y = np.meshgrid(xs, ys)
    return inside(polys, X, Y)


class Grid:
    """Rasterised zones for fast lookups while driving (default 5 cm cells, zone bbox + margin)."""

    def __init__(s, polys, res=0.05, margin=1.0):
        s.polys = polys; s.res = res
        if not polys:
            s.m = None
            return
        a = np.vstack(polys)
        s.ox, s.oy = a[:, 0].min() - margin, a[:, 1].min() - margin
        W = int((a[:, 0].max() + margin - s.ox) / res) + 1; H = int((a[:, 1].max() + margin - s.oy) / res) + 1
        s.m = mask(polys, (H, W), s.ox, s.oy, res)

    def hit(s, x, y):
        if s.m is None:
            return False
        i = int((y - s.oy) / s.res); j = int((x - s.ox) / s.res)
        return 0 <= i < s.m.shape[0] and 0 <= j < s.m.shape[1] and bool(s.m[i, j])

    def ray(s, x, y, yaw, half_w, nose, max_d=3.0, step=0.05):
        """Clear distance past the nose along yaw for a body-wide lane (centre and both edges), max_d if none."""
        if s.m is None:
            return max_d
        H, W = s.m.shape; reach = max_d + nose + half_w
        if not (s.ox - reach <= x <= s.ox + W * s.res + reach and s.oy - reach <= y <= s.oy + H * s.res + reach):
            return max_d
        c, sn = np.cos(yaw), np.sin(yaw)
        d = np.arange(0.0, max_d + nose, step)
        off = np.array([0.0, half_w, -half_w])[:, None]
        j = ((x + d * c - off * sn - s.ox) / s.res).astype(int); i = ((y + d * sn + off * c - s.oy) / s.res).astype(int)
        ok = (i >= 0) & (i < H) & (j >= 0) & (j < W)
        hit = np.zeros(ok.shape, bool); hit[ok] = s.m[i[ok], j[ok]]
        k = np.flatnonzero(hit.any(0))
        return max_d if k.size == 0 else max(0.0, float(d[k[0]]) - nose)
