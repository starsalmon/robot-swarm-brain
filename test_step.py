#!/usr/bin/env python3
"""Drives Smooth.step() with a fake scan/pose/L8/IMU (no robot, nothing published beyond the test's own ROS domain):
run in a container with ROS_DOMAIN_ID=77 so /cmd_vel never reaches Rover.  usage: python3 test_step.py  (from the repo root)"""
import math, os, sys, time
os.environ.setdefault("ROS_DOMAIN_ID", "77"); os.environ["STATUS_FILE"] = "/tmp/test_status.json"; os.environ["GOAL_FILE"] = "/tmp/test_goal.json"
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rclpy
from sensor_msgs.msg import LaserScan
import rover_smooth_drive as R
rclpy.init(); n = R.Smooth(); out = []; n.allow = True; n.t_allow = 1e18   # drive switch on (the HA bridge is not running here)
n.pcmd = type("P", (), {"publish": lambda self, m: out.append((m.linear.x, m.angular.z))})()
n.pses = type("P", (), {"publish": lambda self, m: None})()
def scan(walls):
    m = LaserScan(); m.angle_min = -math.pi; m.angle_increment = math.radians(1); m.range_min = 0.1; m.range_max = 8.0
    m.ranges = [float(walls(math.degrees(m.angle_min) + i)) for i in range(360)]; return m
def setup(pose, wps, walls):
    n.pose = lambda: pose; n.pose_age = 0.0
    n.scan = scan(walls); n.cols = [1.5] * 8
    n.goal = {"mode": "wps", "wps": [list(w) for w in wps], "v": 0.1}; n.goal_mt = 1e18   # read_goal sees no newer file
    n.fails = 0; n.fail_why = ""; n.fail_mt = None; n.fail_tip = None; n.hit_hist = []; n.esc = None; n.escapes = []; n.pin_hist = []; n.spin = None; n.blocked_since = None; n.v = 0.0; n.w = 0.0; n.imu_ok = True; n.imu_ok_t = time.monotonic() - 5; n.bump_t = -1e9
def run(sec, pose=None, walls=None):
    out.clear(); t0 = time.monotonic()
    while time.monotonic() - t0 < sec:
        n.t_scan = n.t_cols = n.t_imu = time.monotonic(); n.step(); time.sleep(0.05)
    return list(out)
open_ = lambda a: 4.0
# 1. carrot ahead in open space: rolls, no exception
setup((0, 0, 0.0), [(3, 0)], open_); o = run(1.5); assert o[-1][0] > 0.0, o[-1]; print("open ahead: rolls", o[-1])
# 2. carrot behind in open space: one continuous turn (no zero gaps), no exception
setup((0, 0, 0.0), [(-3, 0.1)], open_); o = run(3.0); tw = [w for v, w in o if abs(v) < 0.01]
assert sum(1 for w in tw if abs(w) > 0.05) > 0.9 * len(tw), "turn has gaps"; assert len({math.copysign(1, w) for w in tw if abs(w) > 0.05}) == 1; print("behind: continuous turn", o[-1], n.events[-1:])
# 3. a wall swings into the body's radius while turning: stops turning and backs out
setup((0, 0, 0.0), [(-3, 0.1)], open_); run(1.0)
n.scan = scan(lambda a: 0.15 if 80 < a < 100 else 4.0); o = run(1.5); print("wall in swing:", o[:2], o[-1], n.events[-2:])
assert any(v < -0.01 for v, w in o) or all(abs(w) < 0.01 for v, w in o), "should back out or stop turning"
# 3b. run e: two earlier pin escapes within the window must not eat the turn-blocked budget (the first swing_blocked then gave up the run after 1.5 min)
setup((0, 0, 0.0), [(-3, 0.1)], open_); run(1.0); n.pin_hist = [time.monotonic() - 30, time.monotonic() - 20]; n.events = []
n.scan = scan(lambda a: 0.15 if 80 < a < 100 else 4.0); o = run(1.5); print("wall in swing after 2 pins:", n.events[-2:])
assert not any("goal failed" in e for e in n.events), n.events
# 4. dead end, no room (everything within 0.18 m ahead), rear clear: no exception
setup((0, 0, 0.0), [(3, 0)], lambda a: 0.17 if abs(a) < 60 else 2.0); o = run(3.0); print("dead end:", o[-1], n.events[-2:])
# 5. dead end with room turns
setup((0, 0, 0.0), [(3, 0)], lambda a: 0.19 if abs(a) < 20 else 4.0); o = run(3.0); print("blocked ahead:", o[-1], n.events[-2:])

# ---- sideways pin (run d wedge 11:32:40, run c door jamb): real lidar scans, then a kinematic world ----
import json
import escape as ESC
FIX = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "tools", "rover_live_map", "testdata", "escape_scans.json")))
def fixture(name):
    v = FIX[name]; m = LaserScan(); m.angle_min = v["angle_min"]; m.angle_increment = v["inc"]; m.range_min = 0.1; m.range_max = v["range_max"]
    m.ranges = [float("inf") if r is None else float(r) for r in v["ranges"]]; return m
def pin(name, l8=1.5, wps=((3, 0),)):
    setup((0, 0, 0.0), wps, open_); n.scan = fixture(name); n.cols = [l8] * 8; n.esc = None; n.escapes = []; n.pin_hist = []; n.events = []; n.gate.cancel(time.monotonic())
# 6. run d wedge: corridors both blocked, a wall 0.157 m on the left. After the 1.5 s block it rolls forward on a right arc (L8 clear), no exception
pin("d_11_32_40_pinned"); o = run(4.0); print("d wedge:", o[-1], n.events[-3:])
assert any("pinned: escape roll fwd" in e for e in n.events), n.events
mv = [(v, w) for v, w in o if abs(v) > 0.01]; assert mv and all(v > 0 and w < 0 for v, w in mv), "forward on a right arc (away from the wall)"
assert max(v for v, w in o) <= R.V_MIN + 1e-9 and max(abs(w) for v, w in o) <= R.W_MAX + 1e-9, "slow, inside the firmware differential cap"
# 7. same pin, L8 not clear (0.25 m): backs out on the right arc instead, never forward
pin("d_11_32_40_pinned", l8=0.25); o = run(4.0); print("d wedge, L8 close:", o[-1], n.events[-3:])
assert any("pinned: escape roll back" in e for e in n.events), n.events; assert all(v <= 0.0 for v, w in o), "never forward with L8 close"
mv = [(v, w) for v, w in o if abs(v) > 0.01]; assert mv and all(v < 0 and w > 0 for v, w in mv)   # reversing: w = kappa * v, right arc => w > 0 when v < 0
# 8. run c door jamb (real scans, 10:17-10:18). Jamb behind the rear corner: with the goal ahead it just rolls on (no stop, no exception).
pin("c_10_17_12_doorway"); o = run(2.0); print("c doorway (goal ahead):", o[-1], n.events[-3:]); assert o[-1][0] > 0.0, o[-1]
# jamb in contact at the rear-left (10:17:20, deep in the footprint model), goal behind: never rotates into it (no spin command), rolls forward or stays
pin("c_10_17_20_doorway", wps=((-3, 0.1),)); o = run(4.0); print("c doorway (goal behind):", o[-3:], n.events[-3:]); assert all(abs(w) <= R.W_MAX + 1e-9 for v, w in o), "no in-place turn into the jamb"
# jammed with the rear corridor blocked too (10:18:20): escapes or gives up cleanly, slow, no exception
pin("c_10_18_20_pinned"); o = run(5.0); print("c pinned:", o[-1], n.events[-3:]); assert max(abs(v) for v, w in o) <= R.ESC_BACK_V + 1e-9 and max(abs(w) for v, w in o) <= R.W_MAX + 1e-9
# 8b. the pin budget itself: more than ESC_MAX_PINS pins in the window gives up cleanly
pin("d_11_32_40_pinned"); n.pin_hist = [time.monotonic() - 10 * i for i in range(1, R.ESC_MAX_PINS + 1)]; o = run(3.0)
print("pin budget spent:", o[-1], n.events[-2:]); assert any("goal failed: pinned, repeated" in e for e in n.events) and n.fails == 1 and n.goal.get("mode") == "wps", (n.events, n.fails)
# 8c. run f: corner 3 cm inside the front-left (12:13:25), goal behind. Escapes with a swept roll (never the bare back-off + spin that looped), no exception
pin("f_01_13_25", l8=1.2, wps=((-3, 0.1),)); o = run(4.5); print("f corner:", o[-1], n.events[-3:])
assert any("pinned: escape roll" in e for e in n.events), n.events; assert not any("goal failed" in e for e in n.events), n.events
assert all(abs(w) <= R.W_MAX + 1e-9 and abs(v) <= R.ESC_BACK_V + 1e-9 for v, w in o), "slow rolls only, no spin into the corner"
# 8d. run k end (16:40:35): rear-right return 0.114 m (deep in the model), ahead 0.20, L8 0.20 m. Used to give up ("pinned, no clear escape") and end the run;
# now it must reverse/rotate: a swept in-place turn at the escape speed, no goal failure, and the turn really commands rotation
for l8 in (0.20, 1.5):
    pin("k_16_40_35_pinned", l8=l8); o = run(4.0); print("k end pin, L8 %.2f:" % l8, o[-1], n.events[-3:])
    assert any("pinned: escape" in e for e in n.events) and not any("goal failed" in e for e in n.events), n.events; assert n.fails == 0
    mv = [(v, w) for v, w in o if abs(v) > 0.01 or abs(w) > 0.01]; assert mv, "must move"
    assert max(abs(v) for v, w in o) <= R.ESC_BACK_V + 1e-9 and max(abs(w) for v, w in o) <= R.SPIN_W + 1e-9, "slow"
    if l8 < R.ESC_L8_M: assert all(v <= 1e-9 for v, w in o) and any(abs(w) > 0.01 or v < -0.01 for v, w in o), "L8 close: no forward roll, backs out or rotates in place"
# 9. boxed in all round (walls 1-2 cm off the real body on all four sides): gives up cleanly: goal stop, no motion, no grinding
ring = LaserScan(); ring.angle_min = -math.pi; ring.angle_increment = math.radians(1); ring.range_min = 0.1; ring.range_max = 8.0; ring.ranges = [min(0.135 / max(abs(math.cos(math.radians(i - 180))), 1e-6), 0.14 / max(abs(math.sin(math.radians(i - 180))), 1e-6)) for i in range(360)]
setup((0, 0, 0.0), [(3, 0)], open_); n.scan = ring; n.esc = None; n.escapes = []; n.pin_hist = []; n.events = []; o = run(4.0)
print("boxed in:", o[-1], n.events[-2:]); assert any("goal failed: pinned" in e for e in n.events) and n.fails >= 1, n.events; assert all(abs(v) < 1e-9 and abs(w) < 1e-9 for v, w in o[-5:])
# 10. kinematic world: wall 0.157 m to the left (x all along), goal ahead. Rover must escape the pin without the body ever getting closer to the wall than the model
#     allows, and then be free to turn/roll (closest return >= SWEEP_R) or have given up; run end to end through Smooth.step().
def world_scan(x, y, th, segs):
    m = LaserScan(); m.angle_min = -math.pi; m.angle_increment = math.radians(1); m.range_min = 0.1; m.range_max = 8.0; rr = []
    for i in range(360):
        a = th + m.angle_min + i * m.angle_increment; dx, dy = math.cos(a), math.sin(a); best = 8.0
        for (x1, y1, x2, y2) in segs:
            ex, ey = x2 - x1, y2 - y1; den = dx * ey - dy * ex
            if abs(den) < 1e-9: continue
            t = ((x1 - x) * ey - (y1 - y) * ex) / den; u = ((x1 - x) * dy - (y1 - y) * dx) / den
            if t > 0.12 and 0 <= u <= 1: best = min(best, t)
        rr.append(best)
    m.ranges = rr; return m
def sim(sec, pose, segs, wps, l8=1.5):
    x, y, th = pose; setup((x, y, th), wps, open_); n.esc = None; n.escapes = []; n.pin_hist = []; n.events = []; n.gz = 0.0; log = []
    t0 = time.monotonic(); n.cols = [l8] * 8; worst = 9.0
    while time.monotonic() - t0 < sec:
        n.pose = lambda: (x, y, th); n.scan = world_scan(x, y, th, segs); n.t_scan = n.t_cols = n.t_imu = time.monotonic(); out.clear(); n.step()
        c, sn = math.cos(-th), math.sin(-th)
        worst = min(worst, min(ESC.sdf(c * (wx - x) - sn * (wy - y), sn * (wx - x) + c * (wy - y)) for wx in [i / 20.0 for i in range(-60, 61)] for wy in (0.157,)))
        v, w = out[-1] if out else (0.0, 0.0); n.gz = w; x += v * math.cos(th) * 0.05; y += v * math.sin(th) * 0.05; th += w * 0.05; log.append((v, w))
    sim.worst = worst; return (x, y, th), log
wall = [(-3.0, 0.157, 3.0, 0.157)]
p, log = sim(14.0, (0.0, 0.0, 0.0), wall, [(3, 0)])
print("kinematic wall pin: end", [round(v, 2) for v in p], n.events[-3:])
assert any("pinned: escape" in e for e in n.events) or p[0] > 0.3, "rolled on or escaped"
assert p[1] < 0.157 - 0.02 or p[0] > 0.5, "moved off the wall"
assert sum(1 for v, w in log if abs(v) > 0.01 or abs(w) > 0.01) > 0
assert sim.worst > -0.03, sim.worst   # body never pushed deeper into the wall than the 1.3 cm the pin started with (+ model noise)
# 11. same pin with L8 close (no forward): backs out on the arc; ends free or gives up after repeated pins, never deeper into the wall, never forward
p, log = sim(16.0, (0.0, 0.0, 0.0), wall, [(3, 0)], l8=0.25)
print("kinematic wall pin, L8 close: end", [round(v, 2) for v in p], n.events[-3:]); assert sim.worst > -0.03, sim.worst
assert any("pinned: escape roll back" in e for e in n.events) and next(v for v, w in log if abs(v) > 0.01) < 0, "first move is the back-out (never forward with L8 close)"
assert any("goal failed" in e for e in n.events) or p[1] < 0.157 - 0.05, "free of the wall, or failed the goal cleanly"
# 12. kinematic world of run f: convex corner pointing at the front-left (vertex 3 cm inside the footprint), goal behind (west). Must get free and drive on, never give up.
corner = [(0.085, 0.14, 0.45, 0.50), (0.085, 0.14, -0.40, 0.30)]
p, log = sim(24.0, (0.0, 0.0, 0.0), corner, [(-3, 0.1)], l8=1.2)
print("kinematic corner pin: end", [round(v, 2) for v in p], n.events[-4:]); assert not any("goal failed" in e for e in n.events), n.events
assert any("pinned: escape roll" in e for e in n.events); assert math.hypot(p[0], p[1]) > 0.5, "got away from the corner"
# 12b. kinematic world built from the run k end scan itself (16:40:35: wall 0.114 m to the rear-right, deep in the model; L8 0.20 m): Rover must rotate / roll
# free under the real controller, with no goal failure, and be free (turn room) at the end. Walls = polyline through the scan's returns.
kv = FIX["k_16_40_35_pinned"]; kp = ESC.scan_points(kv["angle_min"], kv["inc"], kv["ranges"], rmax=3.0)
ksegs = [(a[0], a[1], b[0], b[1]) for a, b in zip(kp, kp[1:]) if math.hypot(a[0] - b[0], a[1] - b[1]) < 0.15]
p, log = sim(30.0, (0.0, 0.0, 0.0), ksegs, [(3, 0)], l8=0.20)
rot = sum(abs(w) for v, w in log) > 0.5; print("kinematic k end: end", [round(v, 2) for v in p], n.events[-4:], "moved/turned:", rot)
assert not any("goal failed: pinned, no clear escape" in e for e in n.events), n.events
assert any("pinned: escape turn" in e or "pinned: escape roll" in e for e in n.events), n.events
assert abs(p[2]) > 0.05 or math.hypot(p[0], p[1]) > 0.05, "moved or turned away from the wall"
# 13. run g: turn blocked repeatedly (3 in 120 s) fails the GOAL (not the run): held stopped on that goal, status carries fails, a different goal resumes with fresh budgets
setup((0, 0, 0.0), [(-3, 0.1)], open_); run(1.0); n.escapes = [time.monotonic() - 40, time.monotonic() - 20]; n.pin_hist = [time.monotonic() - 10]; n.events = []
n.scan = scan(lambda a: 0.15 if 80 < a < 100 else 4.0); o = run(2.0); print("g: third turn blocked:", n.events[-3:], n.fails, n.goal.get("mode"))
assert n.fails == 1 and any("goal failed: turn blocked repeatedly" in e for e in n.events), (n.fails, n.events); assert n.goal.get("mode") == "wps"
R.STATUS_FILE = "/tmp/ts_status.json"; n.scan = scan(open_); n.step(); n.status(); st = json.load(open(R.STATUS_FILE)); assert st["fails"] == 1 and "turn blocked" in st["fail_why"], st
o = run(2.0); assert all(abs(v) < 1e-9 and abs(w) < 1e-9 for v, w in o[-20:]) and n.why == "stop: goal failed", (o[-1], n.why)       # open scan, same goal: still held
assert n.escapes == [] and n.pin_hist == []
n.goal = {"mode": "wps", "wps": [(3.0, 0.0)], "v": R.CRUISE}; n.goal_mt += 1e4; o = run(1.5); assert o[-1][0] > 0.0, ("different goal must resume", o[-1], n.why)
# 13b. a goal re-sent with the same tip (steer replan) while held stays held; a tip > 0.8 m away releases
n.goal = {"mode": "wps", "wps": [(-3.0, 0.1)], "v": R.CRUISE}; n.goal_mt += 1e4; n.fail_goal("x"); n.goal_mt += 1e4
n.goal = {"mode": "wps", "wps": [(0.5, 0.1), (-3.0, 0.3)], "v": R.CRUISE}; assert n.failed_hold(); n.goal = {"mode": "wps", "wps": [(3.0, 0.0)], "v": R.CRUISE}; assert not n.failed_hold()
# 14. stalls without moving (spin into a contact the footprint model called clear, again and again) fail the goal instead of grinding
setup((0, 0, 0.0), [(3, 0)], open_); n.fails = 0; n.fail_mt = None; t0 = time.monotonic()
for i in range(R.STALL_N): n.hit_hist = getattr(n, "hit_hist", []); n.hit_hist.append((time.monotonic() - 0.1 * (R.STALL_N - i), 0.0, 0.0))
n.step(); assert n.fails == 1 and n.why == "stop: goal failed" and any("stalled repeatedly" in e for e in n.events), (n.fails, n.why, n.events)
print("ok")
