#!/usr/bin/env python3
"""Spin / switch regression test: the real Smooth.step() against a Rover model with the drive board's behaviour (no robot, own ROS domain).
Model: firmware mix (in-place spin when |v| < 0.04 and |w| >= 0.06, equal and opposite wheels clamped to 18-30 % of the band; an arc while
rolling, capped at min(0.06, 0.45 v)), wheel ramps (0.5 /s up, 0.42 /s down), 0.1 s command latency, IMU at 40 Hz with random 0.15-0.2 s gaps,
and a second /cmd_vel publisher that sends a zero Twist every 0.5 s (the HA bridge with the switch off).
usage (repo root, ROS image, ROS_DOMAIN_ID=77):  python3 test_spin.py"""
import math, os, random, sys
os.environ.setdefault("ROS_DOMAIN_ID", "77"); os.environ["STATUS_FILE"] = "/tmp/test_spin_status.json"; os.environ["GOAL_FILE"] = "/tmp/test_spin_goal.json"
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rclpy
from sensor_msgs.msg import LaserScan, Imu
import rover_smooth_drive as R

import rover_model as M
DT = 0.025; LAT = 0.1
class Clk:
    t = 1000.0
    def monotonic(s): return s.t
    def time(s): return s.t
    def sleep(s, d): pass
    def strftime(s, *a): return "00:00:00 "
clk = Clk(); R.time = clk
rclpy.init(); n = R.Smooth(); n.allow = True; n.t_allow = 1e18
pub = []; ses = []
n.pcmd = type("P", (), {"publish": lambda self, m: pub.append((clk.t, m.linear.x, m.angular.z))})()
n.pses = type("P", (), {"publish": lambda self, m: ses.append((clk.t, m.data))})()
wrap = R.wrap

def trial(walls, wps=None, mode="gap", sec=14.0, zeros=True, gaps=True, switch=None, imu_lost=None, seed=1, l8=1.5, esc=None):
    """returns (yaw trace, rotation through the run, events). walls(world_angle) -> range"""
    random.seed(seed); clk.t = 1000.0; pub.clear(); ses.clear(); th = 0.0; rate = 0.0; tot = 0.0; hist = []; trace = []; board = M.Board(M.RATE_PER_BAND, LAT)
    n.pose = lambda: (0.0, 0.0, th); n.pose_age = 0.0; n.cols = [l8] * 8
    n.goal = {"mode": mode, "v": 0.1} if wps is None else {"mode": "wps", "wps": [list(w) for w in wps], "v": 0.1}; n.goal_mt = 1e18
    n.fails = 0; n.esc = None; n.escapes = []; n.pin_hist = []; n.spin = None; n.turn_id = None; n.blocked_since = None; n.v = 0.0; n.w = 0.0; n.events = []
    n.imu_ok = True; n.imu_ok_t = -1e9; n.still_since = clk.t - 10; n.gz = 0.0; n.gz_acc = 0.0; n.turn_hold_until = -1e9; n.d_prev = 0.0; n.gate.cancel(clk.t)
    n.bump_t = -1e9; n.esc = dict(plan=esc, t0=clk.t, last=clk.t, done=0.0, floor=0.0) if esc else None; n.esc_turn_end = False
    n.allow = True; n.t_allow = 1e18; n.was_allowed = False; n.imu_yaw = 0.0; n.t_imu = clk.t
    cmd = (0.0, 0.0); gap_until = -1.0; next_ctl = 0.0; next_zero = 0.5; held = []
    steps = int(sec / DT)
    for i in range(steps):
        t = i * DT; clk.t = 1000.0 + t
        if switch and switch[0] <= t < switch[1]: n.allow = False
        elif switch and t >= switch[1]: n.allow = True; n.t_allow = 1e18
        if n.allow: n.t_allow = 1e18
        if imu_lost and imu_lost[0] <= t < imu_lost[1]: n.imu_ok = False
        elif imu_lost and t >= imu_lost[1] and not n.imu_ok: n.imu_ok = True; n.imu_ok_t = clk.t
        if t >= next_ctl:   # controller at 20 Hz
            next_ctl += 0.05
            ang = th; m = LaserScan(); m.angle_min = -math.pi; m.angle_increment = math.radians(1); m.range_min = 0.1; m.range_max = 8.0
            m.ranges = [float(walls(wrap(ang + m.angle_min + k * m.angle_increment))) for k in range(360)]
            n.scan = m; n.t_scan = n.t_cols = clk.t
            k0 = len(pub); n.step()
            if len(pub) > k0: cmd = (pub[-1][1], pub[-1][2])
        if zeros and t >= next_zero: next_zero += 0.5; cmd = (0.0, 0.0)      # the bridge's zero; the controller overwrites it at its next tick
        rate = board.step(t, cmd, DT)[1]; th = wrap(th + rate * DT); tot += abs(rate) * DT   # drive board: command LAT ago, ramped
        # IMU 40 Hz with random gaps
        if gaps and clk.t > gap_until + 0.3 and random.random() < 0.02: gap_until = clk.t + random.choice((0.15, 0.2))
        if i % 1 == 0 and clk.t > gap_until:
            msg = Imu(); msg.angular_velocity.z = rate; msg.orientation.w = math.cos(th / 2); msg.orientation.z = math.sin(th / 2); n.on_imu(msg)
        trace.append((t, th, rate))
    return trace, tot, list(n.events)

def unwrap(trace):
    y = 0.0; p = trace[0][1]; out = []
    for t, th, r in trace:
        y += wrap(th - p); p = th; out.append(y)
    return out

# A. blocked ahead (wall 0.28 m over +-100 deg), open behind: a non-goal spin to the open side. It must end on the heading it will coast to, then stay put.
# B. goal turn: carrot 161 deg off. Cut with the coast, no leftover angular command. Both over IMU-gap seeds and spin rates (a slippery floor spins faster).
blocked = lambda a: 0.28 if abs(a) < math.radians(100) else 4.0
openw = lambda a: 4.0
for rpb in (12.0, 15.0, 18.0):
    M.RATE_PER_BAND = rpb
    for seed in (1, 2, 3):
        tr, tot, ev = trial(blocked, sec=12.0, seed=seed); y = unwrap(tr); final = math.degrees(y[-1])
        print("A non-goal spin (rate %.0f, seed %d): final yaw %.0f deg, rotated %.0f deg in total" % (rpb, seed, final, math.degrees(tot)))
        assert 100 <= abs(final) <= 230, "should turn to the open side and stop (the 617 deg spin turned %d)" % final
        assert math.degrees(tot) < 260, "total rotation must be one turn to the open side, not repeated spinning"
        tr, tot, ev = trial(openw, wps=[(-3.0, 1.0)], sec=10.0, seed=seed); y = unwrap(tr); final = math.degrees(y[-1])
        print("B goal turn, target 161 (rate %.0f, seed %d): final yaw %.0f deg, rotated %.0f deg in total" % (rpb, seed, final, math.degrees(tot)))
        assert abs(abs(final) - 161) < 45 and math.degrees(tot) < 161 + 60, final
M.RATE_PER_BAND = 15.0
# C. the same turn with the IMU lost mid-spin: rotation commands stop at once (no leftover w), the body only coasts
tr, tot, ev = trial(openw, wps=[(-3.0, 1.0)], sec=8.0, imu_lost=(0.9, 5.0), gaps=False); y = unwrap(tr)
late = [c for c in pub if c[0] > 1000 + 1.1 + 0.2]
print("C imu lost mid-spin: rotated %.0f deg, max |w| after +0.3 s: %.3f, max |v| %.3f" % (math.degrees(tot), max((abs(c[2]) for c in late if c[0] < 1000 + 4.0), default=0), max((abs(c[1]) for c in late if c[0] < 1000 + 4.0), default=0)))
assert max((abs(c[2]) for c in late if c[0] < 1000 + 4.0), default=0) < 0.06, "no spin-range angular command may be left over when the IMU pauses a spin"
assert math.degrees(tot) < 161 + 90
# F. pinned escape turn (plan from escape.py: turn 60 deg left) on open floor: it ends on the predicted landing and the angular command is then zero (not faded out)
for plan_deg in (40.0, 60.0):
    tr, tot, ev = trial(openw, wps=[(3.0, 0.0)], sec=7.0, gaps=False, zeros=False, esc=("turn", 1.0, math.radians(plan_deg)))
    ended = [e for e in ev if "escape ended" in e]; late = [c for c in pub if c[0] > 1000 + 3.0 and c[0] < 1000 + 3.8]
    print("F escape turn %.0f deg: %s rotated %.0f deg in total" % (plan_deg, ended[:1], math.degrees(tot)))
    assert ended and "turned" in ended[0], ev
    assert math.degrees(tot) < plan_deg + 30, "an escape turn must not run on past its planned angle"
# D. the drive switch: off => one stop, then nothing from this node; on => it drives again
tr, tot, ev = trial(openw, wps=[(3.0, 0.0)], sec=9.0, switch=(2.0, 6.0), zeros=False)
off = [c for c in pub if 1000 + 2.0 <= c[0] < 1000 + 6.0]; after = [c for c in pub if c[0] >= 1000 + 6.2]
print("D switch off 4 s: %d cmd_vel from the controller while off (%s), session edges %s, %d after on, last v %.2f" % (len(off), off[:1], [(round(t - 1000, 1), d) for t, d in ses if d is False][:3], len(after), after[-1][1] if after else -1))
assert len(off) == 1 and off[0][1] == 0.0 and off[0][2] == 0.0, "exactly one zero command when the switch goes off, then silence"
assert not [1 for t, d in ses if 1000 + 2.0 < t < 1000 + 6.0 and d], "no session-true while off"
assert after and max(c[1] for c in after) > 0.03, "drives again once the switch is on"
# E. no allow_drive message at all (bridge gone) is the same as off
n.allow = False; n.t_allow = -1e9; n.was_allowed = True; pub.clear(); n.step(); n.step(); print("E no allow message:", pub, n.why)
assert len(pub) == 1 and n.why == "stop: drive switch off"
print("ok")
