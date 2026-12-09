# frontier planner for d.py
import json, os, subprocess, io, math, collections, os, sys, time
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import keepout
BL = os.environ.get("FRONTIER_BL", "/tmp/gb_blacklist.json")
MAP = os.environ.get("FRONTIER_MAP", "/tmp/map")   # MAP.npy + MAP_meta.json, written by mpose.py
KO = os.environ.get("KEEPOUT", "/tmp/keepout.json")   # no-go zones (map frame); missing file = none
def load():
    a = np.load(MAP + ".npy"); meta = json.load(open(MAP + "_meta.json"))
    return a, meta
def scale_cells(n, res):
    """Inflation radii are in cells of the 0.05 m grid; keep the same metres on a finer grid (e.g. 0.025 m)."""
    return max(1, int(round(n * 0.05 / res)))
def dilate(m, r):
    out = m.copy()
    for dy in range(-r, r + 1):
        for dx in range(-r, r + 1):
            if dx * dx + dy * dy > r * r: continue
            out |= np.roll(np.roll(m, dy, 0), dx, 1)
    return out
def ok_goal(x, y, bl, now=None):
    """True unless (x, y) is inside a blacklist entry. Entries: [x, y] (0.8 m, permanent), [x, y, radius_m] or
    [x, y, radius_m, expires_epoch_s] (an area banned for a while after a goal failed)."""
    now = time.time() if now is None else now
    for b in bl:
        r = b[2] if len(b) > 2 else 0.8
        if len(b) > 3 and now > b[3]: continue
        if math.hypot(x - b[0], y - b[1]) <= r: return False
    return True
def plan(px, py, min_d=1.0, infl=5):
    a, M = load(); res = M["res"]; H, W = a.shape
    ko = keepout.mask(keepout.load(KO), a.shape, M["ox"], M["oy"], res)
    occ = (a > 50) | ko; unk = (a < 0) & ~ko; free = (a >= 0) & (a <= 25) & ~ko   # keep-out = wall, never a frontier
    infl = scale_cells(infl, res)
    bad = dilate(occ, infl)
    pas = free & ~bad
    cx, cy = int((px - M["ox"]) / res), int((py - M["oy"]) / res)
    yy, xx = np.ogrid[:H, :W]; near = (xx - cx) ** 2 + (yy - cy) ** 2 <= scale_cells(10, res) ** 2
    pas = pas | (near & free)
    fr = free & ~bad & (np.roll(unk, 1, 0) | np.roll(unk, -1, 0) | np.roll(unk, 1, 1) | np.roll(unk, -1, 1))
    try: bl = json.load(open(BL))
    except Exception: bl = []
    dist = np.full(a.shape, -1, np.int32); par = {}
    q = collections.deque([(cy, cx)]); dist[cy, cx] = 0; best = None
    # PREFER="x0 x1 y0 y1" box or "x1 y1 x2 y2 ..." polygon (live map frame): among reachable frontiers, take the one nearest the middle of that box
    # (e.g. the far-west rooms); with none left inside the box, fall back to the nearest frontier.
    # PREFER_MODE=toward (steer.py REGIONS): with none inside, the reachable frontier nearest the box middle instead.
    pref = os.environ.get("PREFER", "")
    toward = bool(pref) and os.environ.get("PREFER_MODE") == "toward"   # [wps, L, in_box, region_free_m2]; never falls back outside
    if pref:
        pv = [float(v) for v in pref.split()]
        if len(pv) == 4:   # axis-aligned box x0 x1 y0 y1
            PP = [(pv[0], pv[2]), (pv[1], pv[2]), (pv[1], pv[3]), (pv[0], pv[3])]
        else:              # polygon x1 y1 x2 y2 ... (e.g. a reference box rotated into the live frame)
            PP = list(zip(pv[0::2], pv[1::2]))
        pcx = sum(q[0] for q in PP) / len(PP); pcy = sum(q[1] for q in PP) / len(PP)
        def in_pref(x, y):
            c_ = False
            for (x1, y1), (x2, y2) in zip(PP, PP[1:] + PP[:1]):
                if (y1 > y) != (y2 > y) and x < (x2 - x1) * (y - y1) / (y2 - y1) + x1: c_ = not c_
            return c_
        while q:
            y, x = q.popleft()
            if fr[y, x] and dist[y, x] * res >= min_d:
                wx, wy = M["ox"] + (x + .5) * res, M["oy"] + (y + .5) * res
                if in_pref(wx, wy) and ok_goal(wx, wy, bl):
                    n = fr[max(0, y - scale_cells(8, res)):y + scale_cells(8, res) + 1, max(0, x - scale_cells(8, res)):x + scale_cells(8, res) + 1].sum()
                    if n >= scale_cells(10, res):
                        dd = math.hypot(wx - pcx, wy - pcy)
                        if best is None or dd < best[0]: best = (dd, y, x)
            for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
                ny, nx = y + dy, x + dx
                if 0 <= ny < H and 0 <= nx < W and dist[ny, nx] < 0 and pas[ny, nx]:
                    dist[ny, nx] = dist[y, x] + 1; par[(ny, nx)] = (y, x); q.append((ny, nx))
        in_box = best is not None
        free_m2 = 0.0
        if toward:   # mapped floor inside the region (steer.py: a region with floor but no frontier left is done)
            fy, fx = np.nonzero(free); wxs = M["ox"] + (fx + .5) * res; wys = M["oy"] + (fy + .5) * res
            bx = (wxs >= min(q[0] for q in PP)) & (wxs <= max(q[0] for q in PP)) & (wys >= min(q[1] for q in PP)) & (wys <= max(q[1] for q in PP))
            free_m2 = sum(1 for x_, y_ in zip(wxs[bx], wys[bx]) if in_pref(x_, y_)) * res * res
            if best is None:   # region not reached yet: the reachable frontier nearest its middle leads there
                for (y, x) in zip(*np.nonzero(fr & (dist >= 0))):
                    if dist[y, x] * res < min_d: continue
                    wx, wy = M["ox"] + (x + .5) * res, M["oy"] + (y + .5) * res
                    if not ok_goal(wx, wy, bl): continue
                    n = fr[max(0, y - scale_cells(8, res)):y + scale_cells(8, res) + 1, max(0, x - scale_cells(8, res)):x + scale_cells(8, res) + 1].sum()
                    if n < scale_cells(10, res): continue
                    dd = math.hypot(wx - pcx, wy - pcy)
                    if best is None or dd < best[0]: best = (dd, y, x)
        if best is not None: best = best[1:]
        elif os.environ.get("PREFER_ONLY") == "1" or toward: return None
        else:   # nothing left in the preferred box: nearest reachable frontier
            dist[:] = -1; par = {}; q = collections.deque([(cy, cx)]); dist[cy, cx] = 0
    while best is None and q:
        y, x = q.popleft()
        if fr[y, x] and dist[y, x] * res >= min_d:
            wx, wy = M["ox"] + (x + .5) * res, M["oy"] + (y + .5) * res
            if ok_goal(wx, wy, bl):
                n = fr[max(0, y - scale_cells(8, res)):y + scale_cells(8, res) + 1, max(0, x - scale_cells(8, res)):x + scale_cells(8, res) + 1].sum()
                if n >= scale_cells(10, res): best = (y, x); break
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            ny, nx = y + dy, x + dx
            if 0 <= ny < H and 0 <= nx < W and dist[ny, nx] < 0 and pas[ny, nx]:
                dist[ny, nx] = dist[y, x] + 1; par[(ny, nx)] = (y, x); q.append((ny, nx))
    if best is None: return None
    path = [best]
    while path[-1] != (cy, cx): path.append(par[path[-1]])
    path.reverse()
    out = list(polyline(path, pas, M, occ, infl))
    return out + [in_box, round(free_m2, 2)] if toward else out
def plan_to(px, py, tx, ty, infl=5):
    """BFS path from the rover to the passable cell nearest (tx, ty); None if unreachable."""
    a, M = load(); res = M["res"]; H, W = a.shape
    ko = keepout.mask(keepout.load(KO), a.shape, M["ox"], M["oy"], res)
    occ = (a > 50) | ko; free = (a >= 0) & (a <= 25) & ~ko
    infl = scale_cells(infl, res)
    pas = free & ~dilate(occ, infl)
    cx, cy = int((px - M["ox"]) / res), int((py - M["oy"]) / res)
    yy, xx = np.ogrid[:H, :W]; pas = pas | (((xx - cx) ** 2 + (yy - cy) ** 2 <= scale_cells(10, res) ** 2) & free)
    gx, gy = (tx - M["ox"]) / res, (ty - M["oy"]) / res
    dist = np.full(a.shape, -1, np.int32); par = {}
    q = collections.deque([(cy, cx)]); dist[cy, cx] = 0; best = (cy, cx); bd = (cx - gx) ** 2 + (cy - gy) ** 2
    while q:
        y, x = q.popleft()
        d = (x - gx) ** 2 + (y - gy) ** 2
        if d < bd: bd = d; best = (y, x)
        for dy, dx in ((1, 0), (-1, 0), (0, 1), (0, -1), (1, 1), (1, -1), (-1, 1), (-1, -1)):
            ny, nx = y + dy, x + dx
            if 0 <= ny < H and 0 <= nx < W and dist[ny, nx] < 0 and pas[ny, nx]:
                dist[ny, nx] = dist[y, x] + 1; par[(ny, nx)] = (y, x); q.append((ny, nx))
    if best == (cy, cx): return None
    path = [best]
    while path[-1] != (cy, cx): path.append(par[path[-1]])
    path.reverse()
    return list(polyline(path, pas, M, occ, infl))
def prune(path, pas):
    """String-pull a BFS cell path: keep a corner only where the straight line to the next kept cell would leave the
    passable (inflated) grid. Gives straight legs Rover can roll along instead of a cell-by-cell staircase."""
    if len(path) <= 2: return list(path)
    def los(a, b):
        (y0, x0), (y1, x1) = a, b; n = max(abs(y1 - y0), abs(x1 - x0))
        for k in range(1, n):
            y = int(round(y0 + (y1 - y0) * k / n)); x = int(round(x0 + (x1 - x0) * k / n))
            if not pas[y, x]: return False
        return True
    out = [path[0]]; i = 0
    while i < len(path) - 1:
        j = i + 1
        while j + 1 < len(path) and los(path[i], path[j + 1]): j += 1   # extend the leg while it stays clear
        out.append(path[j]); i = j
    return out
PRUNE_EXTRA = int(os.environ.get("PRUNE_EXTRA", "3"))   # cells (0.05 m grid): extra clearance for straightened legs
def polyline(path, pas, M, occ, infl):
    """[waypoints (corners, map frame) after the start cell, length m]. Legs are straightened only where they keep
    PRUNE_EXTRA cells more clearance than the planner's inflation, so corners stay off the walls; tight spots keep the
    BFS path cell by cell."""
    res = M["res"]
    c = prune(path, pas & ~dilate(occ, infl + scale_cells(PRUNE_EXTRA, res)) if PRUNE_EXTRA > 0 else pas)
    w = [(M["ox"] + (x + .5) * res, M["oy"] + (y + .5) * res) for y, x in c]
    L = sum(math.hypot(b[0] - a[0], b[1] - a[1]) for a, b in zip(w, w[1:]))
    return w[1:] if len(w) > 1 else w, L
def blacklist(x, y, radius=None, seconds=None):
    """Permanent 0.8 m entry, or an area ban of `radius` m for `seconds` s."""
    try: bl = json.load(open(BL))
    except Exception: bl = []
    bl = [b for b in bl if len(b) < 4 or time.time() <= b[3]]
    bl.append([x, y] if radius is None else [x, y, radius, time.time() + (seconds or 300.0)]); json.dump(bl, open(BL, "w"))

if __name__ == "__main__":
    import sys
    if sys.argv[1] == "bl": blacklist(float(sys.argv[2]), float(sys.argv[3]), *(float(v) for v in sys.argv[4:6])); print("{}")
    elif sys.argv[1] == "to": print(json.dumps(plan_to(*map(float, sys.argv[2:6]))))   # to PX PY TX TY
    else:
        r = plan(float(sys.argv[1]), float(sys.argv[2]), infl=int(sys.argv[3]) if len(sys.argv) > 3 else 5); print(json.dumps(r))
