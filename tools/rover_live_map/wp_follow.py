"""Path following for rover_smooth_drive (pure functions, unit-tested in test_explore.py).

Rover rolls on arcs no tighter than ~1.2 m radius, so it follows a pruned path (straight legs between corners) by pure
pursuit: it steers at a carrot LOOKAHEAD m further along the path from its closest point. The carrot slides along the path
as Rover moves, so a missed corner is cut on an arc instead of orbited. Rover turns in place only when the carrot is
behind it (TurnGate), as one continuous turn in a direction fixed at the start, with hysteresis so it does not flip
between turning and rolling.
"""
import math

WP_TOL = 0.35   # m: the end of the path this close counts as reached
PASS_M = 0.6    # m: beside the next leg this close (and past the corner) = corner done


def _proj(ax, ay, bx, by, x, y):
    dx, dy = bx - ax, by - ay; L2 = dx * dx + dy * dy
    u = 0.0 if L2 < 1e-9 else max(0.0, min(1.0, ((x - ax) * dx + (y - ay) * dy) / L2))
    px, py = ax + u * dx, ay + u * dy
    return u, px, py, math.hypot(x - px, y - py)


def carrot(wps, x, y, ld, tol=WP_TOL):
    """Pure-pursuit target on the path rover -> wps[0] -> wps[1] ... Trims wps in place: a corner is dropped once it is
    within tol or Rover is past it and on the next leg (projection on wps[0]->wps[1] beyond wps[0], within PASS_M of
    it; never across a U-turn), and the end
    point once within tol. Returns (carrot (x, y) or None when done, metres of path left)."""
    while wps:
        if math.hypot(wps[0][0] - x, wps[0][1] - y) < tol: wps.pop(0); continue
        if len(wps) > 1:
            u, _, _, d = _proj(wps[0][0], wps[0][1], wps[1][0], wps[1][1], x, y)
            if u > 0 and d < PASS_M: wps.pop(0); continue
        break
    if not wps: return None, 0.0
    px, py = x, y
    left = ld; cx, cy = px, py; rem = 0.0; out = None
    for w in wps:
        seg = math.hypot(w[0] - cx, w[1] - cy)
        if out is None:
            if seg >= left: out = (cx + (w[0] - cx) * left / seg, cy + (w[1] - cy) * left / seg)
            else: left -= seg
        rem += seg; cx, cy = w[0], w[1]
    if out is None: out = (wps[-1][0], wps[-1][1])
    return out, rem


class TurnGate:
    """Turn in place or roll, for a target at bearing `want` (rad). Starts a turn only when the target is behind
    (> on_deg) and the body has room to swing (sweep_clear); tighter corners are rolled on the arc, and a wall in the
    way is the controller's dead-end case. The direction is fixed for the whole turn and it rolls again below
    off_deg. After a turn, another needs > again_deg for hold_s (no flip-flopping between turning and rolling)."""
    def __init__(s, on_deg=135.0, off_deg=25.0, again_deg=160.0, hold_s=4.0):
        s.on = math.radians(on_deg); s.off = math.radians(off_deg); s.again = math.radians(again_deg); s.hold = hold_s
        s.dir = None; s.t_end = -1e9

    def turning(s): return s.dir is not None

    def update(s, want, sweep_clear, now):
        """Returns +1/-1 (turn left/right in place) or 0 (roll)."""
        if s.dir is not None:
            if want is None or abs(want) < s.off or not sweep_clear: s.dir = None; s.t_end = now
            return s.dir or 0
        if want is None or not sweep_clear: return 0
        if abs(want) > (s.again if now - s.t_end < s.hold else s.on): s.dir = 1.0 if want >= 0 else -1.0
        return s.dir or 0

    def cancel(s, now):
        if s.dir is not None: s.dir = None; s.t_end = now


def swing_blocked(near, near0, r):
    """During an in-place turn: True when the closest lidar return is inside the body's swing radius r and closer than
    when the turn started (by > 2 cm), i.e. a corner is swinging into something (run c wedged like this on a door jamb)."""
    return near < r and near < near0 - 0.02
