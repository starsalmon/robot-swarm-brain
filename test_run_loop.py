#!/usr/bin/env python3
"""Controller + steer end to end, offline, no robot: a kinematic Rover in a walled world, a fake clock, the real Smooth.step(),
the real steer.main() and the real frontier.py. Cases: a whole house explored (no early end), goal failures injected as in runs e/f/g
(steer blacklists the goal and the area and takes another; the run goes on), and Rover entombed (the only case that may end the run).
Run in the ROS image with ROS_DOMAIN_ID=77 (nothing reaches Rover):  python3 test_run_loop.py [scenario ...]"""
import contextlib, io, json, math, os, shutil, subprocess, sys, tempfile, time as _rt
os.environ.setdefault("ROS_DOMAIN_ID", "77")
import numpy as np
HERE = os.path.dirname(os.path.abspath(__file__)); sys.path.insert(0, HERE)
TMP = tempfile.mkdtemp(prefix="runloop_")
os.environ.update(GOAL_FILE=TMP + "/goal.json", STATUS_FILE=TMP + "/status.json", STOP_FILE=TMP + "/STOP", FRONTIER_MAP=TMP + "/map",
                  FRONTIER_BL=TMP + "/bl.json", KEEPOUT=TMP + "/none.json", PREFER="", PREFER_ONLY="")
import rclpy
from sensor_msgs.msg import LaserScan
import rover_smooth_drive as R
import rover_model
from sensor_msgs.msg import Imu
import steer
FRONT = os.path.join(HERE, "tools", "rover_live_map", "frontier.py")
RES = 0.05; W, H = 240, 180            # 12 m x 9 m
ANG = np.radians(np.arange(-180, 180, 1.0)); D = np.arange(0.10, 8.0, 0.025)
FPX, FPY = np.meshgrid(np.arange(-0.12, 0.1201, 0.02), np.arange(-0.13, 0.1301, 0.02)); FPX = FPX.ravel(); FPY = FPY.ravel()


def house():
    occ = np.ones((H, W), bool)
    def carve(x0, x1, y0, y1): occ[int(y0 / RES):int(y1 / RES), int(x0 / RES):int(x1 / RES)] = False
    carve(0.5, 11.5, 3.5, 4.6)                                   # hall
    carve(0.8, 4.0, 4.7, 8.2); carve(1.9, 2.7, 4.55, 4.75)       # room A (north west)
    carve(5.0, 9.0, 4.7, 8.2); carve(6.5, 7.3, 4.55, 4.75)       # room B
    carve(1.0, 4.5, 0.5, 3.4); carve(2.2, 3.0, 3.35, 3.55)       # room C (south west)
    carve(6.0, 10.5, 0.5, 3.4); carve(8.0, 8.8, 3.35, 3.55)      # room D (south east)
    yy, xx = np.mgrid[0:H, 0:W] * RES                                  # wedge corner on the hall's north wall (triangle (4.6,4.6) (5.2,4.6) (4.6,4.05)) and a post in the hall
    occ |= (xx >= 4.6) & (yy >= 4.05) & (yy <= 4.6) & ((xx - 4.6) / 0.6 + (4.6 - yy) / 0.55 <= 1.0)
    occ[int(3.5 / RES):int(3.8 / RES), int(9.5 / RES):int(9.8 / RES)] = True
    return occ


def box():
    occ = np.ones((H, W), bool); occ[int(5.0 / RES):int(5.35 / RES), int(5.0 / RES):int(5.4 / RES)] = False; return occ


class Clk:
    def __init__(s, sim): s.sim = sim
    def monotonic(s): return s.sim.t
    def time(s): return s.sim.t
    def sleep(s, d): s.sim.advance(d)
    def strftime(s, *a): return _rt.strftime(*a)


class Sim:
    def __init__(s, occ, start, hooks=()):
        s.occ = occ; s.x, s.y, s.th = start; s.start = start; s.t = 1000.0; s.known = np.full((H, W), -1, np.int8)
        s.hooks = list(hooks); s.tickn = 0; s.dist = 0.0; s.rej = 0.0; s.col = 0; s.last = (0.0, 0.0); s.seen = []; s.t0 = s.t
        s.out = []; s.trace = []; s.board = rover_model.Board()   # drive-board model: spin/arc mix, wheel ramps, command latency; yaw rate and yaw reach the controller as IMU
        s.n = n = R.Smooth(); n.pcmd = type("P", (), {"publish": lambda self, m: s.out.append((m.linear.x, m.angular.z))})()
        n.pses = type("P", (), {"publish": lambda self, m: None})(); n.allow = True; n.t_allow = 1e18; n.imu_ok = True; n.imu_ok_t = -1e9; n.goal = {"mode": "stop"}
        n.goal_mt = 0; n.pose_age = 0.0; n.pose = lambda: (s.x, s.y, s.th)
        clk = Clk(s); R.time = clk; steer.time = clk; steer.sh = s.sh; steer.mp = s.mp
        for f in (os.environ["GOAL_FILE"], os.environ["STOP_FILE"], os.environ["FRONTIER_BL"], os.environ["STATUS_FILE"]):
            with contextlib.suppress(FileNotFoundError): os.remove(f)
    def mp(s): return {"x": s.x, "y": s.y, "yaw": math.degrees(s.th)}
    def write_map(s):
        np.save(os.environ["FRONTIER_MAP"] + ".npy", np.where(s.known == 100, 100, s.known).astype(np.int8))
        json.dump(dict(ox=0.0, oy=0.0, res=RES, w=W, h=H), open(os.environ["FRONTIER_MAP"] + "_meta.json", "w"))
    def sh(s, *a, prefer=None, mode=None):
        s.write_map(); args = [sys.executable if v == "python3" else FRONT if v == "/tmp/frontier.py" else v for v in a]
        env = dict(os.environ, PREFER=os.environ.get("PREFER", "") if prefer is None else prefer, PREFER_MODE=mode or "")
        return subprocess.check_output(args, env=env, timeout=120)
    def hits(s):
        a = s.th + ANG; xs = s.x + np.cos(a)[:, None] * D[None]; ys = s.y + np.sin(a)[:, None] * D[None]
        ix = (xs / RES).astype(int); iy = (ys / RES).astype(int); inb = (ix >= 0) & (ix < W) & (iy >= 0) & (iy < H)
        hit = np.ones_like(inb); hit[inb] = s.occ[iy[inb], ix[inb]]
        any_ = hit.any(1); idx = hit.argmax(1); r = np.where(any_, D[idx], np.inf); return r, ix, iy, idx, any_
    def collides(s, x, y, th):
        c, sn = math.cos(th), math.sin(th); xs = x + c * FPX - sn * FPY; ys = y + sn * FPX + c * FPY
        ix = (xs / RES).astype(int); iy = (ys / RES).astype(int)
        return bool((ix < 0).any() or (ix >= W).any() or (iy < 0).any() or (iy >= H).any() or s.occ[iy, ix].any())
    def tick(s):
        n = s.n; r, ix, iy, idx, any_ = s.hits(); s.tickn += 1
        m = LaserScan(); m.angle_min = -math.pi; m.angle_increment = math.radians(1); m.range_min = 0.1; m.range_max = 8.0; m.ranges = [float(v) for v in r]
        n.scan = m; n.t_scan = n.t_cols = n.t_imu = s.t
        deg = np.degrees(ANG); n.cols = [float(min(4.0, r[(np.abs(deg - a) < 3.0)].min())) for a in np.arange(-21, 22, 6.0)][:8]
        for h in s.hooks: h(s)
        if s.tickn % 4 == 0:   # reveal what the lidar saw (free along each ray, wall at the hit) in the planner's map
            for k in range(0, 360, 1):
                last = int(idx[k]) if any_[k] else len(D) - 1
                last = min(last, int(6.0 / 0.025))
                s.known[iy[k, :last][(ix[k, :last] >= 0) & (ix[k, :last] < W) & (iy[k, :last] >= 0) & (iy[k, :last] < H)], ix[k, :last][(ix[k, :last] >= 0) & (ix[k, :last] < W) & (iy[k, :last] >= 0) & (iy[k, :last] < H)]] = 0
                if any_[k] and last == int(idx[k]) and 0 <= ix[k, last] < W and 0 <= iy[k, last] < H: s.known[iy[k, last], ix[k, last]] = 100
        im = Imu(); im.angular_velocity.z = s.board.rate; im.orientation.w = math.cos(s.th / 2); im.orientation.z = math.sin(s.th / 2); n.on_imu(im)
        s.out.clear(); n.step(); v, w = s.out[-1] if s.out else (0.0, 0.0); s.last = (v, w)
        v, rate = s.board.step(s.t, (v, w), 0.05)
        if abs(v) >= 0.04: rate = s.board.rate = w   # rolling: kinematic stand-in (yaw rate = w, as in the earlier sim; the board's arc gain is not modelled); in-place spins use the board model
        if abs(v) > 1e-6 or abs(rate) > 1e-6:
            nx = s.x + v * math.cos(s.th) * 0.05; ny = s.y + v * math.sin(s.th) * 0.05; nt = s.th + rate * 0.05
            if s.collides(nx, ny, nt): s.rej += 0.05; s.col += 1; s.board.stop()
            else: s.dist += math.hypot(nx - s.x, ny - s.y); s.x, s.y, s.th = nx, ny, nt; s.rej = 0.0
            if s.rej >= 1.0: n.ev("stall"); s.rej = 0.0
        else: s.rej = 0.0
        if s.tickn % 5 == 0: n.status()
        for e in n.events:
            if e not in [q[1] for q in s.seen]: s.seen.append((s.t - s.t0, e))
        s.trace.append((s.t - s.t0, s.x, s.y, v, w, n.why))
        s.t += 0.05
    def advance(s, d):
        for _ in range(int(round(d / 0.05))): s.tick()
    def run(s, minutes):
        buf = io.StringIO(); err = None
        with contextlib.redirect_stdout(buf):
            try: steer.main(minutes)
            except Exception as e: err = e
        s.log = buf.getvalue(); s.err = err; return s
    def stats(s):
        tr = s.trace; n = len(tr); roll = sum(1 for t in tr if abs(t[3]) > 0.01); spin = sum(1 for t in tr if abs(t[3]) <= 0.01 and abs(t[4]) > 0.03)
        return dict(sim_s=round(s.t - s.t0), dist=round(s.dist, 1), roll=round(100 * roll / n), spin=round(100 * spin / n), fails=s.n.fails, collisions_rejected=s.col)
    def known_frac(s):
        free = ~s.occ; return float(((s.known == 0) & free).sum() / free.sum())


def lines(sim, key): return [l for l in sim.log.split("\n") if key in l]


def sc_house():
    sim = Sim(house(), (1.2, 4.35, 0.0)).run(10); st = sim.stats(); st["known"] = round(sim.known_frac(), 2)
    print("house:", st, "| goals", len(lines(sim, " goal ")), "| steer end:", lines(sim, "steer end")[-1:], "| events", [e for _, e in sim.seen][:6])
    assert sim.err is None, sim.err
    assert not os.path.exists(os.environ["STOP_FILE"]), "run ended early (STOP written)"; assert sim.t - sim.t0 >= 595, sim.t - sim.t0
    assert st["dist"] > 15, st; assert st["known"] > 0.3, st
    return sim


def sc_inject():
    """e/f/g-style goal failures mid-run: steer blacklists the goal and its area, Rover carries on to other goals, the run is not ended."""
    fire = [60.0, 150.0, 240.0]; done = []
    def hook(s):
        if fire and s.t - s.t0 >= fire[0] and s.n.goal.get("mode") == "wps" and s.n.goal.get("wps"): fire.pop(0); done.append((s.t - s.t0, s.x, s.y, tuple(s.n.goal["wps"][-1]))); s.n.fail_goal("injected (run %s)" % "efg"[len(done) - 1])
    sim = Sim(house(), (1.2, 4.35, 0.0), [hook]).run(8); st = sim.stats(); st["known"] = round(sim.known_frac(), 2)
    print("inject:", st, "| failed goals:", [(round(t), tuple(round(v, 1) for v in g)) for t, _, _, g in done]); print("  steer:", *lines(sim, "rover failed")[:3], sep="\n    ")
    assert sim.err is None, sim.err
    assert len(done) == 3 and sim.n.fails == 3, (len(done), sim.n.fails)
    assert len(lines(sim, "rover failed goal")) == 3 and not lines(sim, "unable to move"), sim.log[-600:]
    assert not os.path.exists(os.environ["STOP_FILE"]) and sim.t - sim.t0 >= 475
    bl = json.load(open(os.environ["FRONTIER_BL"])); assert sum(1 for b in bl if len(b) == 4) == 3 and len(bl) >= 6, bl   # 3 goals: 0.8 m entry + timed area ban each
    for k, (t, x, y, g) in enumerate(done):   # Rover kept moving after each failure, and no later goal sits on a banned goal
        after = [q for q in sim.trace if t + 30 <= q[0] <= t + 60]; assert math.hypot(after[-1][1] - after[0][1], after[-1][2] - after[0][2]) > 0.3 or sim.stats()["dist"] > 10, ("no motion after fail", k)
    failed = []; nxt = 0
    for l in sim.log.split("\n"):
        if "rover failed goal" in l: failed.append(tuple(map(float, l.split("rover failed goal ")[1].split(" (")[0].split(","))))
        elif " goal " in l and "path" in l and failed:
            g = tuple(map(float, l.split(" goal ")[1].split(" path")[0].split(",")))
            for f in failed: assert math.hypot(g[0] - f[0], g[1] - f[1]) > 0.8, ("goal re-sent on a failed goal", g, f)
            nxt += 1
    assert nxt >= 3, nxt
    assert st["dist"] > 10, st
    return sim


def sc_entombed():
    """Rover inside a 0.40 m box: no motion is possible. The goal fails over and over; only this (60 s still, >= 3 failures) may end the run."""
    sim = Sim(box(), (5.2, 5.175, 0.0)).run(6); st = sim.stats()
    print("entombed:", st, "| end:", lines(sim, "unable to move")[-1:], "| ended at sim s", round(sim.t - sim.t0), "| events", [(round(t), e[9:]) for t, e in sim.seen][:25])
    assert sim.err is None, sim.err
    assert lines(sim, "unable to move") and os.path.exists(os.environ["STOP_FILE"]), sim.log[-800:]
    assert 60 <= sim.t - sim.t0 <= 240, sim.t - sim.t0; assert st["fails"] >= 3, st
    assert math.hypot(sim.x - 5.2, sim.y - 5.175) < 0.2, "moved?"
    return sim


def sc_switch():
    """The HA drive switch goes off for 120 s mid-run (longer than the 45 s stall and 60 s immobility clocks): Rover sits still, sends nothing but
    one stop, steer blacklists nothing and does not end the run, and the run goes on when the switch is back."""
    win = (100.0, 220.0); sent = []
    def hook(s):
        t = s.t - s.t0; s.n.allow = not (win[0] <= t < win[1]); s.n.t_allow = 1e18
    sim = Sim(house(), (1.2, 4.35, 0.0), [hook])
    orig = sim.n.pcmd.publish; sim.n.pcmd = type("P", (), {"publish": lambda self, m: (sent.append((sim.t - sim.t0, m.linear.x, m.angular.z)), orig(m))})()
    sim.run(8); st = sim.stats(); st["known"] = round(sim.known_frac(), 2)
    off = [q for q in sent if win[0] <= q[0] < win[1]]; moved = [q for q in sim.trace if win[0] + 5 <= q[0] < win[1]]
    print("switch:", st, "| cmd_vel while off:", off, "| no progress lines:", len(lines(sim, "no progress")))
    assert sim.err is None, sim.err
    assert len(off) == 1 and off[0][1] == 0.0 and off[0][2] == 0.0, off
    assert max(math.hypot(q[1] - moved[0][1], q[2] - moved[0][2]) for q in moved) < 0.01, "Rover moved with the switch off"
    assert not lines(sim, "unable to move") and not os.path.exists(os.environ["STOP_FILE"]) and sim.t - sim.t0 >= 475
    assert not [l for l in lines(sim, "no progress") if "drive switch off" in l], lines(sim, "no progress")
    assert st["dist"] > 8, st
    return sim


SC = {"house": sc_house, "inject": sc_inject, "entombed": sc_entombed, "switch": sc_switch}
if __name__ == "__main__":
    rclpy.init(); names = sys.argv[1:] or list(SC)
    for k in names: SC[k]()
    print("ok"); shutil.rmtree(TMP, ignore_errors=True)
