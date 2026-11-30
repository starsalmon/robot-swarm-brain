#!/usr/bin/env python3
"""Rover's local explorer (Cain 2026-11-30): the default EXPLORE for rover_behaviour.py.

It is the look -> decide -> short purposeful move loop Grok Bot used to drive Rover by hand in the 30 Nov play run
(rover_pilot.py), run entirely on the NUC, so no images or per-step decisions leave the house:

  look     360 deg lidar (body-wide corridors at any bearing, 8 sectors), slam_toolbox map + map pose, L8/side ToF
  decide   1. boxed in (nose < STOP_M and no gap >= GAP_M within +-50 deg): back out if the tail is clear, then
              turn to the most open bearing. Never sits still waiting.
           2. otherwise head for the nearest worthwhile map frontier (BFS over the inflated map, the unexplored
              edge), or with no frontier the most open, least-visited bearing.
           3. goal more than PIVOT_DEG off the nose: turn on the spot to it (EKF yaw), else a short "go" run
              (<= GO_S) that steers through the widest body-wide gap within +-50 deg biased to the goal.
  recover  bump/stall, or a move that makes no progress (wheel/EKF pose and yaw frozen): back out + turn away.
           Repeated escapes or no net progress -> calls for help on the speaker (rate-limited) and keeps trying.
  vision   optional text hints from rover_vision.py (/rover/vision/label): "looking into the gap under a bed /
           table" ends the run, blacklists that spot and turns away (the lidar sees straight under tall beds).

Pure Python + numpy, no ROS, so it can be replayed offline. Subclasses Explorer so rover_behaviour's guard keeps
using the same ToF ray inputs. Speeds are /cmd_vel units the firmware expects: forward is a power fraction
(>= EXPLORE_V_FLOOR moves on carpet), pivots are clamped to 0.10 and arcs to min(0.06, 0.45 v) by the firmware.
"""
import math, random, threading, time
from collections import deque

import numpy as np

from rover_explore import Explorer

E = lambda k, d: type(d)(__import__("os").environ.get(k, d))

NOSE = E("LOCAL_NOSE_M", 0.12)          # lidar centre -> front bumper
TAIL = E("LOCAL_TAIL_M", 0.12)          # lidar centre -> rear bumper
HALF_W = E("LOCAL_HALF_W", 0.17)        # body half width used for corridors (pilot value)
SECT = ["F", "FL", "L", "BL", "B", "BR", "R", "FR"]


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Planner:
    """Frontier goal on the slam map. Grid downsampled to CELL m, occupied cells inflated by INFLATE m, BFS from Rover."""

    def __init__(s):
        s.CELL = E("LOCAL_CELL_M", 0.10)
        s.INFLATE = E("LOCAL_INFLATE_M", 0.20)
        s.LOOK = E("LOCAL_LOOKAHEAD_M", 0.8)
        s.MIN_CLUSTER = int(E("LOCAL_MIN_FRONTIER_CELLS", 3))
        # 2026-11-30 floor test 1: a 0.4-0.6 m frontier beside the desk (lidar can't resolve it from there) flipped
        # sides as Rover pivoted -> 1190 deg of turning in 30 s. Anything this close would already be mapped if it could be.
        s.MIN_DIST = E("LOCAL_MIN_FRONTIER_M", 1.0)
        s.STICKY_M = E("LOCAL_GOAL_STICKY_M", 0.6)     # keep the previous goal unless another is clearly better

    def plan(s, data, w, h, res, ox, oy, pose, visited=None, blacklist=(), now=0.0, prev_goal=None):
        if pose is None or not w or not h:
            return None
        k = max(1, int(round(s.CELL / res))); cell = k * res
        g = np.asarray(data, dtype=np.int16).reshape(h, w)
        H, W = (h + k - 1) // k, (w + k - 1) // k
        pad = np.full((H * k, W * k), -1, np.int16); pad[:h, :w] = g
        blk = pad.reshape(H, k, W, k)
        occ = (blk > 65).any(axis=(1, 3))
        free = ((blk >= 0) & (blk <= 25)).any(axis=(1, 3)) & ~occ
        unknown = ~occ & ~free
        r = int(math.ceil(s.INFLATE / cell))
        blocked = occ.copy()
        for dy in range(-r, r + 1):
            for dx in range(-r, r + 1):
                if dx * dx + dy * dy > r * r or (dx == 0 and dy == 0): continue
                blocked[max(0, dy):H + min(0, dy), max(0, dx):W + min(0, dx)] |= occ[max(0, -dy):H - max(0, dy), max(0, -dx):W - max(0, dx)]
        passable = free & ~blocked
        unk_n = np.zeros_like(unknown)
        unk_n[1:, :] |= unknown[:-1, :]; unk_n[:-1, :] |= unknown[1:, :]; unk_n[:, 1:] |= unknown[:, :-1]; unk_n[:, :-1] |= unknown[:, 1:]
        frontier = passable & unk_n
        rx, ry, ryaw = pose
        cx, cy = int((rx - ox) / cell), int((ry - oy) / cell)
        if not (0 <= cx < W and 0 <= cy < H):
            return dict(err="off map")
        start = None
        for rad in range(0, 5):                       # Rover's own cell can sit in the inflation next to a wall
            best = None
            for dy in range(-rad, rad + 1):
                for dx in range(-rad, rad + 1):
                    x, y = cx + dx, cy + dy
                    if 0 <= x < W and 0 <= y < H and passable[y, x]:
                        d = dx * dx + dy * dy
                        if best is None or d < best[0]: best = (d, x, y)
            if best: start = best[1:]; break
        if start is None:
            return dict(err="no free cell near Rover")
        pas = passable.ravel(); fr = frontier.ravel()
        dist = np.full(H * W, -1, np.int32); par = np.full(H * W, -1, np.int32)
        s0 = start[1] * W + start[0]; dist[s0] = 0
        q = deque([s0]); reached = []
        while q:
            i = q.popleft(); d = dist[i]
            if fr[i]: reached.append(i)
            x = i % W
            for j in ((i - W) if i >= W else -1, (i + W) if i + W < H * W else -1, (i - 1) if x > 0 else -1, (i + 1) if x < W - 1 else -1):
                if j >= 0 and dist[j] < 0 and pas[j]:
                    dist[j] = d + 1; par[j] = i; q.append(j)
        n_reach = int((dist >= 0).sum())
        if not reached:
            return dict(err="no reachable frontier", reach_m2=round(n_reach * cell * cell, 1))
        rset = set(reached); seen = set(); clusters = []
        for i in reached:                             # 8-connected clusters of reachable frontier cells
            if i in seen: continue
            comp = []; st = [i]; seen.add(i)
            while st:
                c = st.pop(); comp.append(c); x, y = c % W, c // W
                for dy in (-1, 0, 1):
                    for dx in (-1, 0, 1):
                        n = (y + dy) * W + (x + dx)
                        if (dx or dy) and 0 <= x + dx < W and 0 <= y + dy < H and n in rset and n not in seen:
                            seen.add(n); st.append(n)
            clusters.append(comp)
        best = None
        for comp in clusters:
            if len(comp) < s.MIN_CLUSTER: continue
            near = min(comp, key=lambda c: dist[c]); dm = dist[near] * cell
            if dm < s.MIN_DIST: continue
            gx = ox + (near % W + 0.5) * cell; gy = oy + (near // W + 0.5) * cell
            mx = ox + (np.mean([c % W for c in comp]) + 0.5) * cell; my = oy + (np.mean([c // W for c in comp]) + 0.5) * cell
            brg = wrap(math.atan2(gy - ry, gx - rx) - ryaw)
            cost = dm - 0.04 * min(len(comp), 40) + E("LOCAL_TURN_COST_M", 0.8) * abs(brg) / math.pi
            if visited is not None:
                cost += 0.6 * min(2.0, visited(mx, my, now))
            if prev_goal is not None and min(math.hypot(gx - prev_goal[0], gy - prev_goal[1]), math.hypot(mx - prev_goal[0], my - prev_goal[1])) < 0.6:
                cost -= s.STICKY_M                         # commitment: no flip-flopping between similar goals
            for bx, by in blacklist:
                if math.hypot(gx - bx, gy - by) < 0.7 or math.hypot(mx - bx, my - by) < 0.7: cost += 6.0
            if best is None or cost < best[0]:
                best = (cost, near, dm, len(comp), (gx, gy), (mx, my))
        if best is None:
            return dict(err="frontiers all too small/close", n=len(clusters))
        cost, tgt, dm, n, gxy, mxy = best
        path = []; i = tgt
        while i >= 0: path.append(i); i = par[i]
        path.reverse()
        wp = gxy
        for c in path:                                # lookahead waypoint along the BFS path
            px, py = ox + (c % W + 0.5) * cell, oy + (c // W + 0.5) * cell
            if math.hypot(px - rx, py - ry) >= s.LOOK: wp = (px, py); break
        return dict(bearing=wrap(math.atan2(wp[1] - ry, wp[0] - rx) - ryaw), wp=wp, goal=gxy, centroid=mxy, path_m=round(dm, 2),
                    size=n, n_clusters=len(clusters), cost=round(cost, 2), reach_m2=round(n_reach * cell * cell, 1))


STUCK_FIRST = ["Help, I'm stuck!", "Uh oh, I'm stuck!", "Little help here? I'm stuck."]
STUCK_AGAIN = ["Still stuck, please help!", "Hello? I'm still stuck!", "Rover needs rescuing!"]


class LocalExplorer(Explorer):
    def __init__(s, say=None, log=None):
        super().__init__()
        s.say_fn = say or (lambda t: None); s.log = log or (lambda t: None)
        s.V_GO = E("LOCAL_V_GO", 0.15)            # open-floor run speed (pilot "go": 0.16)
        s.V_SLOW = E("LOCAL_V_SLOW", 0.11)        # near things / steering hard (>= V_FLOOR 0.095)
        s.V_BACK = E("LOCAL_V_BACK", -0.12)
        s.PIVOT_W = E("LOCAL_PIVOT_W", 0.12)      # firmware clamps pivots to 0.10
        s.ARC_W = E("LOCAL_ARC_W", 0.06)          # firmware arc cap at cruise
        s.STOP_M = E("LOCAL_STOP_M", 0.25)        # lidar clearance from the nose: stop the run, turn/back out
        s.GAP_M = E("LOCAL_GAP_M", 0.45)          # a body-wide gap must be this deep to drive into it
        s.BACK_CLEAR = E("LOCAL_BACK_CLEAR_M", 0.30)
        s.BACK_S = E("LOCAL_BACK_S", 1.6)
        s.GO_S = E("LOCAL_GO_S", 7.0)
        s.PIVOT_DEG = E("LOCAL_PIVOT_DEG", 55.0)
        s.TURN_TOL = math.radians(E("LOCAL_TURN_TOL_DEG", 10.0))
        s.TURN_MAX_S = E("LOCAL_TURN_MAX_S", 9.0)
        s.SETTLE_S = E("LOCAL_SETTLE_S", 0.35)   # pause between moves so lidar/EKF catch up (pilot waited 0.6 s)
        s.NOPROG_S = E("LOCAL_NOPROG_S", 2.5)
        s.STUCK_WIN = E("LOCAL_STUCK_WIN_S", 45.0)
        s.STUCK_R = E("LOCAL_STUCK_R_M", 0.35)
        s.TAIL_SIDE = E("TAIL_SIDE_M", 0.18)
        s.CALL_S = E("LOCAL_CALL_S", 30.0)
        s.CHARGE_V = E("LOCAL_CHARGE_V", 8.55)   # above a resting full 2S pack: a charger is on
        s.CHARGE_RISE = E("LOCAL_CHARGE_RISE_V", 0.06)
        s.xs = s.ys = None; s.t_pts = -1e9
        s.opose = None; s.t_opose = -1e9; s.m2o = None; s.t_m2o = -1e9
        s.map = None; s.t_map = -1e9; s.plan = None; s.t_plan = -1e9
        s.vision = None; s.t_vision = -1e9; s.t_under_say = -1e9
        s.batt = deque(); s.moving_t = -1e9
        s.visits = {}; s.t_visit = -1e9
        s.blacklist = []                           # (x, y, t_until) map points to avoid
        s.acts = deque(); s.act = None; s.t_settle = -1e9
        s.escapes = deque(); s.track = deque(); s.stuck = False; s.t_call = -1e9; s.n_call = 0
        s.bump_t = -1e9; s.t_done_wall = 0.0; s.last = ""; s.lock = threading.Lock(); s.running = False
        s.planner = Planner(); s._th = None; s.near_goal = {}; s.active = False
        s.path_total = 0.0; s.path_at_map = 0.0; s.map_stamp = None; s.t_stale_log = -1e9
        s.fwd_ok = (True, -1e9); s.t_fwd_bad_since = 0.0; s.t_fwd_say = -1e9

    # ---------------- inputs ----------------
    def on_scan_xy(s, xs, ys, now):
        s.xs = np.asarray(xs, float); s.ys = np.asarray(ys, float); s.t_pts = now

    def on_fodom(s, x, y, yaw, now):
        if s.opose is not None:
            d = math.hypot(x - s.opose[0], y - s.opose[1])
            if d < 0.5: s.path_total += d                    # ignore odom resets
        s.opose = (x, y, yaw); s.t_opose = now

    def on_map_tf(s, tx, ty, tyaw, now):
        s.m2o = (tx, ty, tyaw); s.t_m2o = now

    def on_map(s, data, w, h, res, ox, oy, now, stamp=None):
        with s.lock: s.map = (data, w, h, res, ox, oy); s.t_map = now
        if stamp is None or stamp != s.map_stamp:              # slam integrated new scans
            s.map_stamp = stamp; s.path_at_map = s.path_total

    def map_stale(s):
        """slam_toolbox only re-stamps /map when it integrates scans, which it does every 0.15 m of travel. Rover has
        driven > 1 m and the map has not changed: slam is not mapping (30 Nov: hung node), so its frontiers are fiction."""
        return s.path_total - s.path_at_map > E("LOCAL_MAP_STALE_M", 1.0)

    def on_vision(s, d, now):
        s.vision = d; s.t_vision = now

    def on_batt(s, v, now):
        s.batt.append((now, v))
        while s.batt and now - s.batt[0][0] > 120: s.batt.popleft()

    def on_bump(s, now, why="bump"):
        if now - s.bump_t < 1.5: return
        s.bump_t = now; s.log(f"local: {why} -> back out and turn")
        s.escape(now, why)

    # ---------------- state ----------------
    def mpose(s, now=None):
        """Map-frame pose: slam map->odom (tf) composed with the EKF odom pose. Falls back to odom if no map tf."""
        if s.opose is None: return None
        x, y, a = s.opose
        if s.m2o is None: return (x, y, a)
        tx, ty, ta = s.m2o; c, sn = math.cos(ta), math.sin(ta)
        return (tx + c * x - sn * y, ty + sn * x + c * y, wrap(a + ta))

    def yaw(s, now):
        return s.opose[2] if s.opose is not None and now - s.t_opose < 0.6 else None

    def charging(s, now):
        if not s.batt: return False
        v = s.batt[-1][1]
        if v >= s.CHARGE_V: return True
        idle = now - s.moving_t > 120
        old = [b for t, b in s.batt if now - t > 60]
        return bool(idle and old and v - min(old) >= s.CHARGE_RISE)

    def visited(s, x, y, now):
        e = s.visits.get((int(math.floor(x / 0.5)), int(math.floor(y / 0.5))))
        return 0.0 if e is None else e[0] * math.exp(-(now - e[1]) / 300.0)

    def _visit(s, now):
        p = s.mpose(now)
        if p is None or now - s.t_visit < 0.5: return
        s.t_visit = now; k = (int(math.floor(p[0] / 0.5)), int(math.floor(p[1] / 0.5)))
        v, t = s.visits.get(k, (0.0, now))
        s.visits[k] = (v * math.exp(-(now - t) / 300.0) + 0.5 / 10.0, now)   # ~1.0 after 10 s in one cell

    # ---------------- geometry (rover_pilot) ----------------
    def scan_ok(s, now):
        return s.xs is not None and now - s.t_pts < 0.6

    def corridor(s, sign):
        sel = (np.abs(s.ys) < HALF_W) & (sign * s.xs > 0)
        return float((sign * s.xs[sel]).min() - (NOSE if sign > 0 else TAIL)) if sel.any() else 9.0

    def ray_clear(s, h, cap=3.0):
        c, sn = math.cos(h), math.sin(h)
        xr = s.xs * c + s.ys * sn; yr = -s.xs * sn + s.ys * c
        sel = (xr > 0) & (np.abs(yr) < HALF_W)
        return float(min(cap, (xr[sel] - NOSE).min())) if sel.any() else cap

    def swing(s):
        """Points a pivot would sweep: inside the body's turning circle (SWING_R) but outside the body itself.
        Returns (n, mean x) of those points. A door jamb beside the body here gets clipped by the corners."""
        r = np.hypot(s.xs, s.ys)
        body = (np.abs(s.xs) < NOSE) & (np.abs(s.ys) < HALF_W - 0.03)
        sel = (r < E("LOCAL_SWING_R", 0.24)) & ~body
        return int(sel.sum()), (float(s.xs[sel].mean()) if sel.any() else 0.0)

    def sectors(s):
        r = np.hypot(s.xs, s.ys); a = np.degrees(np.arctan2(s.ys, s.xs))
        k = (((a + 22.5) % 360) // 45).astype(int)
        return {n: round(float(r[k == i].min()), 2) if (k == i).any() else 9.0 for i, n in enumerate(SECT)}

    def best_gap(s, want_deg, span=50, step=10):
        best = None
        for d in range(-span, span + 1, step):
            cl = s.ray_clear(math.radians(d))
            sc = min(cl, 1.5) - 0.008 * abs(d - max(-span, min(span, want_deg)))
            if best is None or sc > best[0]: best = (sc, d, cl)
        return best[1], best[2]

    def most_open(s, now, exclude_front=60, prefer=None):
        """Most open bearing all round (deg, +left), skipping +-exclude_front; ties broken toward novelty/prefer."""
        p = s.mpose(now); best = None
        for d in range(-180, 180, 15):
            if abs(d) < exclude_front: continue
            cl = s.ray_clear(math.radians(d))
            sc = min(cl, 2.5)
            if p is not None:
                h = p[2] + math.radians(d)
                sc -= 0.4 * min(1.5, s.visited(p[0] + math.cos(h), p[1] + math.sin(h), now))
                if s._blacklisted(p[0] + 0.8 * math.cos(h), p[1] + 0.8 * math.sin(h), now): sc -= 2.0
            if prefer is not None: sc -= 0.15 * abs(wrap(math.radians(d - prefer))) / math.pi
            if best is None or sc > best[0]: best = (sc, d, cl)
        return best[1], best[2]

    def toward(s, gd):
        """Bearing to turn to for a goal at gd deg: gd itself if a body-wide gap >= GAP_M opens that way, else the
        nearest bearing (15 deg steps) that has one. (None, None) if nothing all round is drivable."""
        cl = s.ray_clear(math.radians(gd))
        if cl >= s.GAP_M: return int(round(gd)), cl
        best = None
        for d in range(-180, 180, 15):
            c = s.ray_clear(math.radians(d))
            if c < s.GAP_M: continue
            sc = min(c, 1.5) - 0.012 * abs(math.degrees(wrap(math.radians(d - gd))))
            if best is None or sc > best[0]: best = (sc, d, c)
        return (best[1], best[2]) if best else (None, None)

    def _blacklisted(s, x, y, now):
        s.blacklist = [b for b in s.blacklist if b[2] > now]
        return any(math.hypot(x - bx, y - by) < 0.6 for bx, by, _ in s.blacklist)

    def side_tight(s, now):
        out = {}
        for nm in ("left", "right"):
            ry = s.rays.get(nm)
            if ry and now - ry[2] < 0.6 and ry[1] < s.TAIL_SIDE: out[nm] = ry[1]
        return out

    # ---------------- planner thread ----------------
    def start(s):
        if s._th is None:
            s.running = True; s._th = threading.Thread(target=s._plan_loop, daemon=True); s._th.start()

    def stop(s):
        s.running = False

    def _plan_loop(s):
        while s.running:
            t0 = time.monotonic()
            try:
                with s.lock: m = s.map
                p = s.mpose(t0)
                if m is not None and s.map_stale():
                    s.plan = dict(err="map stale: slam not integrating scans"); s.t_plan = time.monotonic()
                    if t0 - s.t_stale_log > 30: s.t_stale_log = t0; s.log("local: WARNING /map has not changed over >1 m of driving (slam not mapping): frontiers off, open/unvisited steering only")
                elif m is not None and p is not None and s.m2o is not None:
                    bl = [(x, y) for x, y, tu in s.blacklist if tu > t0]
                    prev = s.plan.get("goal") if s.plan else None
                    r = s.planner.plan(*m, pose=p, visited=s.visited, blacklist=bl, now=t0, prev_goal=prev)
                    if r is not None:
                        r["pose"] = p; s.plan = r; s.t_plan = time.monotonic()
                        s._goal_watch(r, p, s.t_plan)
            except Exception as e:                    # never let a planner bug stop the explorer; it falls back
                s.plan = dict(err=f"planner: {e}"); s.t_plan = time.monotonic()
            time.sleep(max(0.2, 1.0 - (time.monotonic() - t0)))

    def _goal_watch(s, r, p, now):
        """A frontier goal Rover has been within GOAL_NEAR_M of for GOAL_NEAR_S (summed) without it clearing cannot be
        mapped from here (under furniture, behind legs): blacklist it for 5 min so the planner moves on."""
        g = r.get("goal")
        if g is None: return
        k = (round(g[0] / 0.5), round(g[1] / 0.5))
        if math.hypot(g[0] - p[0], g[1] - p[1]) < E("LOCAL_GOAL_NEAR_M", 1.2) and s.active:
            s.near_goal[k] = s.near_goal.get(k, 0.0) + 1.0
            if s.near_goal[k] >= E("LOCAL_GOAL_NEAR_S", 10.0):
                s.blacklist.append((g[0], g[1], now + 300.0)); s.near_goal[k] = 0.0
                s.log(f"local: frontier at ({g[0]:.1f}, {g[1]:.1f}) not clearing from close by, skipping it for 5 min")

    def goal_bearing(s, now):
        """(bearing rad rel. to the nose, label) from a fresh frontier plan, re-aimed from the current pose."""
        p = s.plan
        if p is None or "wp" not in p or now - s.t_plan > 4.0: return None, None
        cur = s.mpose(now)
        if cur is None: return None, None
        wx, wy = p["wp"]
        if s._blacklisted(p["goal"][0], p["goal"][1], now): return None, None
        return wrap(math.atan2(wy - cur[1], wx - cur[0]) - cur[2]), f"frontier {p['path_m']:.1f} m away"

    # ---------------- decisions ----------------
    def decide(s, now):
        """One look -> decide, like a pilot.py look. Returns a list of actions (dicts) with a why."""
        if not s.scan_ok(now): return [dict(k="hold", why="lidar stale")]
        ahead, behind = s.corridor(1), s.corridor(-1)
        g, label = s.goal_bearing(now)
        if g is None:
            d, cl = s.most_open(now, exclude_front=-1, prefer=0)
            g, label = math.radians(d), f"open/unvisited {cl:.1f} m"
        gd = math.degrees(g)
        v = s.vision if now - s.t_vision < 5.0 else None
        if v and v.get("t", 0) < s.t_done_wall: v = None          # frame taken before the last move ended: stale view
        if v and v.get("under_furniture") and abs(gd) < 35:
            s._blacklist_ahead(now, 120.0)
            od, ocl = s.most_open(now, exclude_front=60)
            return [dict(k="turn", deg=od, why=f"camera: '{v.get('caption', '')[:50]}' looks like under furniture, turning away {od:+d} deg")]
        d, cl = s.best_gap(gd)
        if ahead < s.STOP_M and cl < s.GAP_M:
            od, ocl = s.most_open(now, exclude_front=60, prefer=gd)
            acts = []
            if behind >= s.BACK_CLEAR: acts.append(dict(k="back", t=s.BACK_S, why=f"boxed (ahead {ahead:.2f} m, best gap {cl:.2f} m): back out"))
            acts.append(dict(k="turn", deg=od, why=f"boxed: turn {od:+d} deg to open {ocl:.1f} m"))
            return acts
        if abs(gd) > s.PIVOT_DEG:
            td, tcl = s.toward(gd)
            acts = []
            if td is None:                                   # no drivable bearing anywhere: back out, then most open
                od, ocl = s.most_open(now, exclude_front=60, prefer=gd)
                if behind >= s.BACK_CLEAR: acts.append(dict(k="back", t=s.BACK_S, why=f"no gap >= {s.GAP_M:.2f} m all round: back out"))
                acts.append(dict(k="turn", deg=od, why=f"no gap all round: turn {od:+d} deg to most open {ocl:.1f} m"))
                return acts
            if abs(td) <= s.PIVOT_DEG:                       # goal side is walled off; the way round starts ahead: drive it
                return [dict(k="go", want=math.radians(td), detour=True, why=f"detour: {label} at {gd:+.0f} deg is walled off, drive the open way {td:+d} deg ({tcl:.1f} m)")]
            tight = s.side_tight(now)
            if tight and behind >= s.BACK_CLEAR:
                acts.append(dict(k="back", t=1.0, why=f"tail tight {tight}: back off before pivoting"))
            note = "" if td == round(gd) else f" (straight at it is blocked, open way {tcl:.1f} m)"
            acts.append(dict(k="turn", deg=td, why=f"turn {td:+d} deg toward {label} at {gd:+.0f} deg{note}"))
            return acts
        return [dict(k="go", want=g, why=f"go: {label}, bearing {gd:+.0f} deg, gap {cl:.1f} m at {d:+d} deg, ahead {ahead:.2f} m")]

    def _blacklist_ahead(s, now, ttl):
        p = s.mpose(now)
        if p is None: return
        for dd in (0.5, 1.0):
            s.blacklist.append((p[0] + dd * math.cos(p[2]), p[1] + dd * math.sin(p[2]), now + ttl))
        if s.plan and "goal" in s.plan: s.blacklist.append((s.plan["goal"][0], s.plan["goal"][1], now + ttl))

    def escape(s, now, why, big=False):
        if not s.scan_ok(now):
            s.acts.clear(); s.act = None; return
        behind = s.corridor(-1)
        last_dir = getattr(s, "esc_dir", 0)
        od, ocl = s.most_open(now, exclude_front=90 if big else 60)
        if big and last_dir and (od > 0) == (last_dir > 0):     # repeated: try the other way round this time
            od2, ocl2 = s.most_open(now, exclude_front=90, prefer=-150 * (1 if last_dir > 0 else -1))
            if ocl2 > 0.4: od, ocl = od2, ocl2
        s.esc_dir = od
        s.acts.clear(); s.act = None
        if behind >= s.BACK_CLEAR:
            s.acts.append(dict(k="back", t=s.BACK_S, why=f"escape ({why}): back out, rear {behind:.2f} m"))
        s.acts.append(dict(k="turn", deg=od, why=f"escape ({why}): turn {od:+d} deg to open {ocl:.1f} m"))
        s.escapes.append(now)

    def _say(s, now, text):
        s.log(f"local: say '{text}'"); s.say_fn(text)

    def _stuck_check(s, now):
        p = s.mpose(now)
        if p is None: return
        s.track.append((now, p[0], p[1]))
        while s.track and now - s.track[0][0] > s.STUCK_WIN: s.track.popleft()
        while s.escapes and now - s.escapes[0] > 60: s.escapes.popleft()
        span = now - s.track[0][0] if s.track else 0
        far = max((math.hypot(x - p[0], y - p[1]) for _, x, y in s.track), default=0.0)
        stuck = (span > s.STUCK_WIN - 1 and far < s.STUCK_R) or len(s.escapes) >= 3
        if stuck and not s.stuck:
            s.stuck = True; s.n_call = 0; s._blacklist_ahead(now, 90.0)
        elif not stuck and s.stuck and far > 0.6:
            s.stuck = False; s._say(now, random.choice(["Phew, I'm free!", "Got out! Back to exploring.", "Free again!"]))
        if s.stuck and now - s.t_call > s.CALL_S:
            s.t_call = now; s._say(now, random.choice(STUCK_FIRST if s.n_call == 0 else STUCK_AGAIN)); s.n_call += 1
            s.escape(now, "stuck", big=True); s.escapes.clear()

    def reset(s, now):
        s.active = False
        s.acts.clear(); s.act = None; s.track.clear(); s.escapes.clear(); s.stuck = False; s.t_settle = now; s.moving_t = now

    # ---------------- 20 Hz ----------------
    def step(s, now):
        s.active = True
        s._visit(now)
        if s.charging(now):
            s.reset(now); return 0.0, 0.0, f"local: charging ({s.batt[-1][1]:.2f} V), motors held"
        if not s.scan_ok(now):
            s.reset(now); return 0.0, 0.0, "local: lidar stale, holding"
        ok, t_ok = s.fwd_ok
        if not ok and now - t_ok < 1.0 and now - s.t_fwd_bad_since > 2.0:
            # rover_behaviour's guard allows no forward motion without fresh front L8 / front ToF (30 Nov test: Pro S3
            # front ToFs stopped publishing). Driving on would only turn on the spot and fake "stuck": hold and say why.
            if now - s.t_fwd_say > 120: s.t_fwd_say = now; s._say(now, "My front sensors aren't giving readings. I can't drive forward.")
            s.reset(now); return 0.0, 0.0, "local: no valid front L8/ToF range, guard blocks forward; holding"
        if ok: s.t_fwd_bad_since = now
        s._stuck_check(now)
        a = s.act
        if a is None:
            if now < s.t_settle: return 0.0, 0.0, "local: settle " + s.last
            if not s.acts:
                for x in s.decide(now): s.acts.append(x)
            a = s.act = s.acts.popleft(); a["t0"] = now
            a["p0"] = s.opose; a["y0"] = s.yaw(now); a["t_wall"] = time.time(); s.last = a["why"]; s.log("local: " + a["why"])
            if a["k"] == "go" and a["y0"] is not None: a["want_w"] = a["y0"] + a["want"]   # world-fixed run heading
            if a["k"] == "turn" and a["y0"] is not None:
                a["acc"] = 0.0; a["ylast"] = a["y0"]; a["target"] = math.radians(a["deg"])
        v, w, why = s._run(a, now)
        if now - s.moving_t > 6.0 and s.act is None:          # decisions keep ending without motion: shake it up
            s.log("local: 6 s without commanding motion -> escape"); s.moving_t = now
            s.escape(now, "no motion for 6 s"); s.t_settle = now
            return 0.0, 0.0, "local: no motion for 6 s, escaping"
        if a is s.act and a["k"] != "hold" and now - a["t0"] > s.NOPROG_S and s._noprog(a, now):
            s.log(f"local: no progress on {a['k']} after {now - a['t0']:.1f}s -> escape")
            if a["k"] == "go" and s.plan and "goal" in s.plan:
                # the goal we were failing to reach: skip it for 2 min, or the next decision turns straight back to it
                s.blacklist.append((s.plan["goal"][0], s.plan["goal"][1], now + 120.0))
            s.escape(now, f"no progress on {a['k']}"); s.t_settle = now + s.SETTLE_S
            return 0.0, 0.0, "local: no progress, escaping"
        if abs(v) > 0.02 or abs(w) > 0.02: s.moving_t = now
        return v, w, "local: " + why

    def _noprog(s, a, now):
        """True if the last NOPROG_S of a move produced no pose or yaw change (wedged / vetoed / wheels slipping)."""
        h = a.setdefault("ph", deque())
        if s.opose is not None: h.append((now, s.opose))
        while h and now - h[0][0] > s.NOPROG_S: h.popleft()
        if len(h) < 5 or now - h[0][0] < s.NOPROG_S - 0.3: return False
        (x0, y0, a0), (x1, y1, a1) = h[0][1], h[-1][1]
        return math.hypot(x1 - x0, y1 - y0) < 0.02 and abs(wrap(a1 - a0)) < math.radians(4)

    def _done(s, now):
        s.act = None; s.t_settle = now + s.SETTLE_S; s.t_done_wall = time.time()

    def _run(s, a, now):
        k = a["k"]
        if k == "hold":
            s._done(now); return 0.0, 0.0, a["why"]
        if k == "nudge":
            c = s.corridor(1 if a["v"] > 0 else -1)
            if now - a["t0"] >= a["t"] or c < 0.18:
                s._done(now); return 0.0, 0.0, a["why"] + " (done)"
            return a["v"], 0.0, a["why"]
        if k == "back":
            if now - a["t0"] >= a["t"] or s.corridor(-1) < 0.20:
                s._done(now); return 0.0, 0.0, a["why"] + " (done)"
            return s.V_BACK, 0.0, a["why"]
        if k == "turn":
            y = s.yaw(now)
            if y is None or "acc" not in a:
                s._done(now); return 0.0, 0.0, a["why"] + " (no yaw, skipped)"
            a["acc"] += wrap(y - a["ylast"]); a["ylast"] = y
            rem = a["target"] - a["acc"]
            n, mx = s.swing()
            if n >= 2 and abs(rem) >= s.TURN_TOL and a.get("nudges", 0) < 3:
                # something inside the turning circle (door jamb, chair leg): a pivot would clip it with a corner.
                # Shuffle away from it first (forward if it is behind the axle, back if in front), then finish the turn.
                ahead, behind = s.corridor(1), s.corridor(-1)
                fwd = (mx < 0 and ahead >= 0.25) or (behind < 0.25 and ahead >= 0.25)
                if fwd or behind >= 0.25:
                    nxt = dict(a, deg=math.degrees(rem), nudges=a.get("nudges", 0) + 1, why=a["why"].split(" | ")[0] + " | after shuffle")
                    for key in ("acc", "ylast", "target", "ph", "t0"): nxt.pop(key, None)
                    s.acts.appendleft(nxt)
                    s.acts.appendleft(dict(k="nudge", v=s.V_SLOW if fwd else s.V_BACK, t=0.9,
                                           why=f"turning circle has {n} points ({'behind' if mx < 0 else 'ahead'}): shuffle {'forward' if fwd else 'back'} first"))
                    s._done(now); return 0.0, 0.0, "pivot would clip something, shuffling first"
            if abs(rem) < s.TURN_TOL or now - a["t0"] > s.TURN_MAX_S:
                s._done(now); return 0.0, 0.0, a["why"] + f" (turned {math.degrees(a['acc']):+.0f})"
            return 0.0, math.copysign(s.PIVOT_W, rem), a["why"] + f" ({math.degrees(rem):+.0f} to go)"
        if k == "go":
            if now - a["t0"] > (3.0 if a.get("detour") else s.GO_S):
                s._done(now); return 0.0, 0.0, a["why"] + " (run done)"
            v = s.vision if now - s.t_vision < 4.0 else None
            if v and v.get("under_furniture") and v.get("t", 0) > a.get("t_wall", 0):
                s._blacklist_ahead(now, 120.0); s._done(now)
                if now - s.t_under_say > 60: s.t_under_say = now; s._say(now, "That looks like under the bed. Going around.")
                return 0.0, 0.0, "camera says under furniture, ending run"
            g, _ = s.goal_bearing(now)
            y = s.yaw(now)
            fixed = wrap(a["want_w"] - y) if ("want_w" in a and y is not None) else a["want"]
            if a.get("detour"): g = None                    # detour runs hold their own heading for 3 s
            want = fixed if g is None else g
            if g is not None and abs(math.degrees(g)) > 75:
                s._done(now); return 0.0, 0.0, f"goal now {math.degrees(g):+.0f} deg, re-deciding"
            p = s.plan
            cur = s.mpose(now)
            if g is not None and p and cur and math.hypot(p["goal"][0] - cur[0], p["goal"][1] - cur[1]) < 0.25:
                s._done(now); return 0.0, 0.0, "reached frontier"
            ahead = s.corridor(1)
            d, cl = s.best_gap(math.degrees(want))
            if cl < s.GAP_M or (ahead < s.STOP_M and abs(d) < 20):
                s._done(now); return 0.0, 0.0, f"blocked (ahead {ahead:.2f} m, best gap {cl:.2f} m)"
            if ahead < s.STOP_M:
                return 0.0, math.copysign(s.PIVOT_W, d), f"nose {ahead:.2f} m, pivot toward gap {d:+d}"
            v = s.V_GO if cl > 0.9 and abs(d) <= 20 and ahead > 0.6 else s.V_SLOW
            w = max(-s.ARC_W, min(s.ARC_W, s.ARC_W * d / 30.0))
            return v, w, f"go gap {d:+d} deg {cl:.1f} m, ahead {ahead:.2f} m"
        s._done(now); return 0.0, 0.0, "unknown action"

    def summary(s, now):
        p = s.mpose(now); pl = s.plan if now - s.t_plan < 4.0 else None
        return dict(act=None if s.act is None else s.act["k"], why=s.last, queued=len(s.acts), stuck=s.stuck,
                    pose=None if p is None else [round(p[0], 2), round(p[1], 2), round(math.degrees(p[2]))],
                    map_tf=now - s.t_m2o < 5.0,
                    plan=None if pl is None else {k: (round(v, 2) if isinstance(v, float) else v) for k, v in pl.items() if k in ("path_m", "size", "n_clusters", "err", "reach_m2")},
                    vision=None if s.vision is None or now - s.t_vision > 10 else s.vision.get("caption"))
