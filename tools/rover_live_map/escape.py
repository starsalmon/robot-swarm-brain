"""Pinned-body escape: swept-footprint checks on the lidar scan (pure functions, unit-tested in test_explore.py/test_step.py).

The corridor checks in rover_smooth_drive treat a return beside the body (|y| < half-width, x ~ 0) as blocking both
straight ahead and straight behind, so a body pinned sideways against a jamb could neither roll nor turn (run c wedged
on a door jamb, run d on a wall at 0.16 m). Here the body is a rectangle (x -REAR..NOSE, y +-BODY_HALF_W, lidar at the origin)
and every candidate motion is swept in small steps: a return may not end up closer
to the rectangle than FLOOR = min(MARGIN, closest return now) - TOL. A body already touching a wall (model overlap of a
centimetre or two) may therefore slide along it but never get closer than it already is. Nothing here skips an obstacle check: it only decides which
slow escape motion, if any, is safe; with none, Rover gives up cleanly.
"""
import math

NOSE = 0.12; REAR = 0.12                      # body ends from the lidar centre
BODY_HALF_W = 0.13                            # the body's real half-width (wheel track 0.13 m + wheels): Rover rolls with walls 13-16 cm beside the lidar
CORR_HALF_W = 0.17                            # half-width of the corridor ahead that must be clear (as the controller's ray checks): the body plus room to steer
MARGIN = 0.02                                 # m kept clear of every return that is not already closer
TOL = 0.005                                   # m model noise: a return may not get closer than now by more than this
LOOK = 0.55                                   # m: returns farther than this cannot be reached by an escape motion
STEP_M = 0.02; STEP_RAD = math.radians(2.0)


def sdf(x, y):
    """Signed distance from (x, y) to the footprint rectangle (negative inside)."""
    qx = abs(x - (NOSE - REAR) / 2) - (NOSE + REAR) / 2; qy = abs(y) - BODY_HALF_W
    return math.hypot(max(qx, 0.0), max(qy, 0.0)) if qx > 0 or qy > 0 else max(qx, qy)


def near_points(pts):
    return [(x, y, sdf(x, y)) for x, y in pts if x * x + y * y < LOOK * LOOK]


def floor_of(pts):
    """Clearance every return must keep during an escape: MARGIN, or what it is now when already closer (minus TOL)."""
    return min([MARGIN] + [d for _, _, d in near_points(pts)]) - TOL


def _ok(pts0, mv, floor):
    """True when every return keeps clearance >= floor after `mv(x, y) -> (x', y')` (robot-frame motion of the return)."""
    for x, y, d0 in pts0:
        xx, yy = mv(x, y)
        if sdf(xx, yy) < floor: return False
    return True


def _pose_after(kappa, sign, l):
    """Body pose change after travelling l metres (sign +1 forward, -1 back) on curvature kappa (1/m, + = left):
    (heading change th, translation tx, ty in the starting robot frame)."""
    if abs(kappa) < 1e-9: return 0.0, sign * l, 0.0
    th = sign * kappa * l
    return th, math.sin(th) / kappa, (1 - math.cos(th)) / kappa


def _moved(x, y, th, tx, ty):
    """Where a fixed return appears in the robot frame after the body moved by (th, tx, ty)."""
    dx, dy = x - tx, y - ty; c, s = math.cos(th), math.sin(th)
    return c * dx + s * dy, -s * dx + c * dy


def _ok_at(p0, floor, kappa, sign, l):
    th, tx, ty = _pose_after(kappa, sign, l)
    return all(sdf(*_moved(x, y, th, tx, ty)) >= floor for x, y, _ in p0)


def turn_clear(pts, direction, max_deg=120.0, floor=None):
    """Radians the body can rotate in place (direction +1 = left/ccw, -1 = right/cw) before a return gets closer than allowed."""
    p0 = near_points(pts); a = 0.0; floor = floor_of(pts) if floor is None else floor
    while a < math.radians(max_deg):
        n = a + STEP_RAD; c, s = math.cos(direction * n), math.sin(direction * n)   # robot turns +dir: returns turn -dir
        if not all(sdf(c * x + s * y, -s * x + c * y) >= floor for x, y, _ in p0): break
        a = n
    return a


def roll_clear(pts, sign, kappa=0.0, max_m=0.5, floor=None):
    """Metres the body can roll (sign +1 forward, -1 back) on curvature kappa before a return gets closer than allowed."""
    p0 = near_points(pts); l = 0.0; floor = floor_of(pts) if floor is None else floor
    while l < max_m:
        if not _ok_at(p0, floor, kappa, sign, l + STEP_M): break
        l += STEP_M
    return l


def closest_after(pts, kappa, sign, l):
    """Closest lidar return (m from the lidar) once the body has rolled l metres: what the controller calls `near`."""
    th, tx, ty = _pose_after(kappa, sign, l)
    return min((math.hypot(*_moved(x, y, th, tx, ty)) for x, y in pts), default=9.0)


ARC_K = 1.0 / 1.2                              # tightest rolling arc (curvature 1/m): firmware differential cap at crawl speed
ROLL_CAP_M = 0.35                              # longest single escape roll
TURN_DEEP_M = 0.02; MIN_ROLL_M = 0.10; MIN_TURN_DEG = 20.0; GAIN_M = 0.02


def ahead_after(pts, kappa, sign, l):
    """Forward corridor clearance (m from the nose, as the controller's ray(0)) once the body has rolled l metres."""
    th, tx, ty = _pose_after(kappa, sign, l); best = 3.0
    for x, y in pts:
        xx, yy = _moved(x, y, th, tx, ty)
        if xx > 0 and abs(yy) < CORR_HALF_W: best = min(best, xx - NOSE)
    return best


def freed(pts, kappa, sign, l, room_m, free_ahead):
    """Controller is free again after the roll: room to turn (closest return >= room_m + 2 cm) or a clear forward corridor."""
    return closest_after(pts, kappa, sign, l) >= room_m + 0.02 or ahead_after(pts, kappa, sign, l) >= free_ahead


def turn_gain(pts, direction, rad):
    """Clearance gained by rotating in place rad radians (direction +1 left, -1 right): closest sdf of the near returns after, minus now."""
    p0 = near_points(pts)
    if not p0: return 0.0
    c, s = math.cos(direction * rad), math.sin(direction * rad)
    return min(sdf(c * x + s * y, -s * x + c * y) for x, y, _ in p0) - min(d for _, _, d in p0)


def plan_escape(pts, fwd_ok=False, room_m=0.24, free_ahead=0.30):   # room_m: turn room wanted (SWEEP_R 0.20 + margin)
    """Best slow escape for a pinned body, or None (give up cleanly). Every candidate is swept against the footprint:
    straight back, back on a left/right arc and (only when the L8 ToF is clear, fwd_ok) forward on the same arcs.
    1. A roll that leaves the controller free (room to turn, or a clear forward corridor: e.g. rolling past an object that sits
       beside the front corner), at its shortest such length (>= 6 cm), shortest first.
    2. Else a roll that at least gains GAIN_M of clearance (longest useful length, >= MIN_ROLL_M), best clearance first.
    3. Else an in-place turn the sweep allows (>= MIN_TURN_DEG; the direction that gains the most clearance, then the more clear arc). With the body
       already deep in contact (a return more than TURN_DEEP_M inside the real body: a wall merely touching the flank is ~0, not deep) the turn must also free it (gain >= GAIN_M): rotating one way
       moves the touching wall away from the footprint (run k end: +6 cm), whereas a ring or a jamb that rotation drags along gains nothing.
       The controller aborts a turn on no rotation, approach, bump or stall.  4. Else None: boxed in, no safe roll or turn exists.
    Returns ('roll', sign, kappa, metres) | ('turn', direction, radians) | None."""
    now = min((math.hypot(x, y) for x, y in pts), default=9.0); floor = floor_of(pts); cands = []; gains = []
    for sign in ((1, -1) if fwd_ok else (-1,)):
        for k in (0.0, ARC_K, -ARC_K):
            lmax = roll_clear(pts, sign, k, ROLL_CAP_M, floor); best = (now, 0.0); n = 0; done = False
            while (n + 1) * STEP_M <= lmax + 1e-9:
                n += 1; l = n * STEP_M; c = closest_after(pts, k, sign, l)
                if c > best[0] + 1e-9: best = (c, l)
                if l >= 0.06 and freed(pts, k, sign, l, room_m, free_ahead): cands.append((l, -sign, abs(k), ("roll", sign, k, l))); done = True; break
            if not done and best[1] >= MIN_ROLL_M and best[0] >= now + GAIN_M: gains.append((min(best[0], room_m + 0.02), -best[1], ("roll", sign, k, best[1])))
    if cands: return min(cands)[3]
    if gains: return max(gains)[2]
    best = None                                       # in-place turn: tried whenever the swept footprint allows it (a body already in contact
    for d in (1, -1):                                 # with a wall can still rotate: no return ever gets closer than it is now), never given up on
        a = min(turn_clear(pts, d, 120.0, floor), math.radians(60))
        if a < math.radians(MIN_TURN_DEG): continue
        g = turn_gain(pts, d, a)
        if floor < -TURN_DEEP_M - TOL and g < GAIN_M: continue   # in contact (deep in the model): turn only the way that really frees the body
        key = (round(g / 0.005), a, d)
        if best is None or key > best[0]: best = (key, d, a)
    return ("turn", float(best[1]), best[2]) if best is not None else None


def scan_points(angle_min, inc, ranges, rmax=8.0, self_m=0.12):
    return [(r * math.cos(angle_min + i * inc), r * math.sin(angle_min + i * inc)) for i, r in enumerate(ranges)
            if r is not None and math.isfinite(r) and self_m < r < rmax]
