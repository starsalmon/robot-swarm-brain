#!/usr/bin/env python3
"""Offline tests for explore goal handling and waypoint following (no ROS, no motion): python3 test_explore.py

Replays the three circling episodes of house_full_20261209b (steer log: goal, planned path length every ~20 s), a
kinematic model of Rover rolling at its measured minimum arc (1.2 m radius, 0.1 m/s) on pure pursuit, the turn gate,
the run-c wedge, path pruning and region frontiers.
"""
import json, math, os, sys, tempfile, unittest
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from progress import GoalProgress, Immobility
from frontier import ok_goal
from wp_follow import carrot, TurnGate, swing_blocked

# (seconds from episode start, goal x, goal y, path m) from steer_house_full_20261209b.log
EP_A = [(0, -3.34, -3.44, 2.7), (20, -3.34, -3.44, 3.4), (41, -3.34, -3.45, 2.2), (61, -3.34, -3.40, 3.1), (82, -3.34, -3.40, 2.4),
        (102, -3.34, -3.40, 2.2), (122, -3.34, -3.40, 3.1), (142, -3.34, -3.40, 2.2), (162, -3.34, -3.40, 2.6), (183, -3.34, -3.40, 2.4)]
EP_B = [(0, 0.46, 2.15, 8.2), (20, 0.46, 2.15, 8.1), (40, 0.46, 2.15, 6.6), (60, 0.46, 2.15, 5.1), (80, 0.46, 2.15, 6.3), (100, 0.46, 2.15, 7.8),
        (120, 0.46, 2.15, 6.2), (140, 0.46, 2.15, 4.2), (160, 0.41, 2.15, 2.2), (181, 0.41, 2.15, 2.4), (202, 0.41, 2.15, 1.9), (223, 0.41, 2.15, 2.1),
        (244, 0.41, 2.15, 4.9), (265, 0.41, 2.15, 6.4), (286, 0.41, 2.15, 6.8), (307, 0.41, 2.15, 4.7), (328, 0.41, 2.15, 2.2), (349, 0.41, 2.15, 2.7),
        (370, 0.41, 2.15, 2.6), (391, 0.41, 2.15, 3.0), (411, 0.41, 2.15, 5.4), (432, 0.41, 2.15, 5.5), (453, 0.42, 2.15, 2.9)]
EP_C = [(0, 5.87, 2.45, 8.9), (20, 5.87, 2.45, 9.8), (40, 5.87, 2.45, 9.2), (60, 5.87, 2.45, 7.7), (80, 5.87, 2.45, 7.1), (100, 5.87, 2.45, 8.2),
        (120, 5.87, 2.45, 9.4), (140, 5.87, 2.45, 8.8), (160, 5.87, 2.45, 8.8), (180, 5.87, 2.45, 9.1), (200, 5.87, 2.45, 9.7), (220, 5.87, 2.45, 9.2)]


def replay(ep, step=1.0):
    """Feed the logged plans to GoalProgress (checked every second like steer.py); time it gives up, or None."""
    g = GoalProgress(); i = 0; t = 0.0
    while t <= ep[-1][0] + 20:
        while i < len(ep) and ep[i][0] <= t: g.update(ep[i][1:3], ep[i][3], t); i += 1
        if g.stalled(t): return t
        t += step
    return None


class TestProgress(unittest.TestCase):
    def test_circling_episodes_give_up(self):
        for name, ep, by in (("A", EP_A, 100), ("B", EP_B, 260), ("C", EP_C, 130)):
            t = replay(ep)
            self.assertIsNotNone(t, name); self.assertLessEqual(t, by, name)   # logged: 204 s, 474 s, 223 s with no give-up

    def test_steady_progress_never_stalls(self):
        ep = [(10 * k, 3.0, 4.0, 8.0 - 0.6 * k) for k in range(12)]
        self.assertIsNone(replay(ep))

    def test_long_path_budget(self):   # creeping progress that never ends is still capped
        g = GoalProgress(); g.update((0, 0), 4.0, 0)
        for k in range(1, 40): g.update((0, 0), 4.0 - 0.45 * k if k < 8 else 0.4, 10 * k)
        self.assertIsNotNone(g.stalled(60 + 25 * 4 + 1))

    def test_oscillating_goals_keep_timers(self):   # two frontiers chosen in turn must not reset each other
        g = GoalProgress(); gave_up = None
        for k in range(30):
            t = 10 * k; goal = (0, 0) if k % 2 == 0 else (3, 0)
            g.update(goal, 3.0, t)
            if g.stalled(t + 9): gave_up = t + 9; break
        self.assertIsNotNone(gave_up); self.assertLess(gave_up, 120)

    def test_moving_frontier_is_new_goal(self):
        g = GoalProgress(); self.assertEqual(g.update((0, 0), 3, 0), "new"); self.assertEqual(g.update((0.5, 0), 3, 10), "same")
        self.assertEqual(g.update((2.0, 0), 3, 20), "new")


V = 0.10; R = 1.2; W_ROLL = V / R; W_SPIN = math.radians(20); DT = 0.05


def follow(wps, t_max=120.0, x=0.0, y=0.0, th=0.0, ld=0.9):
    """Kinematic Rover: rolls at V with yaw rate capped at V/R (its ~1.2 m minimum arc), pure pursuit on the path, and
    turns in place (one continuous turn at 20 deg/s) only when TurnGate says so. Returns (time to finish or None,
    number of in-place turns, fraction of time turning)."""
    wps = [list(w) for w in wps]; t = 0.0; gate = TurnGate(); turns = 0; t_turn = 0.0
    while t < t_max:
        c, _ = carrot(wps, x, y, ld)
        if c is None: return t, turns, t_turn / max(t, 1e-9)
        want = (math.atan2(c[1] - y, c[0] - x) - th + math.pi) % (2 * math.pi) - math.pi
        was = gate.turning(); d = gate.update(want, True, t)
        if d:
            turns += not was; th += d * W_SPIN * DT; t += DT; t_turn += DT; continue
        w = max(-W_ROLL, min(W_ROLL, W_ROLL * want / math.radians(40)))
        th += w * DT; x += V * math.cos(th) * DT; y += V * math.sin(th) * DT; t += DT
    return None, turns, t_turn / t


DOOR = [(0.6, 0), (1.2, 0), (1.2, 0.6), (1.2, 1.2), (1.2, 1.8)]          # east, then a 90 deg turn north through a doorway
BACK = [(-0.6, 0.0), (-1.2, 0.0)]                                          # goal straight behind (after a replan)
LONG = [(3.0, 0.0), (3.0, 3.0), (0.0, 3.0)]                                # two 90 deg corners in open space


class TestFollow(unittest.TestCase):
    def test_corner_rolls_without_turning(self):   # a 90 deg corner is rolled on the arc, no stop-and-spin
        t, turns, frac = follow(DOOR); self.assertIsNotNone(t); self.assertLess(t, 60); self.assertEqual(turns, 0)

    def test_long_path_rolls(self):
        t, turns, frac = follow(LONG); self.assertIsNotNone(t); self.assertEqual(turns, 0)

    def test_behind_one_turn(self):   # goal behind: exactly one continuous in-place turn, then rolls
        t, turns, frac = follow(BACK); self.assertIsNotNone(t); self.assertEqual(turns, 1); self.assertLess(t, 40)

    def test_gate_latches_direction(self):   # bearing flipping across +-180 must not flip the turn (run c ground a jamb so)
        g = TurnGate(); self.assertEqual(g.update(math.radians(170), True, 0), 1.0)
        self.assertEqual(g.update(math.radians(-175), True, 0.5), 1.0); self.assertEqual(g.update(math.radians(-170), True, 1.0), 1.0)
        self.assertEqual(g.update(math.radians(20), True, 2.0), 0)

    def test_gate_hysteresis(self):
        g = TurnGate(); self.assertEqual(g.update(math.radians(140), True, 0), 1.0); g.update(math.radians(10), True, 1)
        self.assertEqual(g.update(math.radians(140), True, 2), 0)          # within hold: needs > 160
        self.assertEqual(g.update(math.radians(140), True, 6), 1.0)        # after hold
        self.assertEqual(TurnGate().update(math.radians(100), True, 0), 0)  # 100 deg off: roll, no turn

    def test_gate_needs_room(self):
        self.assertEqual(TurnGate().update(math.radians(170), False, 0), 0)

    def test_carrot_slides_along(self):
        w = [[1.0, 0.0], [1.0, 2.0]]; c, rem = carrot(w, 0.0, 0.0, 0.9); self.assertAlmostEqual(c[0], 0.9, 2)
        w = [[1.0, 0.0], [1.0, 2.0]]; c, rem = carrot(w, 1.05, 0.5, 0.9); self.assertEqual(len(w), 1); self.assertAlmostEqual(c[1], 1.4, 1)
        w = [[1.0, 0.0], [1.0, 0.5], [0.0, 0.5]]; carrot(w, 0.2, 0.05, 0.9); self.assertEqual(len(w), 3)   # U-turn: no shortcut
        w = [[1.0, 0.0]]; c, rem = carrot(w, 0.8, 0.0, 0.9); self.assertIsNone(c); self.assertEqual(w, [])

    def test_wedge_turn_stops(self):   # closest returns during run c's last turns (10:17:04-10:17:12): stop at the jamb
        seq = [0.39, 0.38, 0.29, 0.32, 0.14]; near0 = seq[0]; hit = None
        for i, n in enumerate(seq):
            if n >= 0.20: near0 = min(near0, n)
            if swing_blocked(n, near0, 0.20): hit = i; break
        self.assertEqual(hit, 4)
        self.assertFalse(swing_blocked(0.18, 0.18, 0.20))   # a wall already that close at the start is not a reason to stop


class TestRegionFrontier(unittest.TestCase):
    """frontier.py PREFER_MODE=toward on a synthetic house: mapped room on the left, unmapped room right of a door."""
    def setUp(s):
        s.d = tempfile.mkdtemp(); a = np.full((60, 100), -1, np.int8)
        a[5:55, 5:50] = 0; a[5:55, 50] = 100; a[20:40, 50] = 0                      # left room, wall with a 1 m door
        a[4, 4:52] = 100; a[55, 4:52] = 100; a[4:56, 4] = 100
        a[20:40, 51:56] = 0                                                       # a little seen through the door
        np.save(s.d + "/m.npy", a); json.dump({"ox": 0, "oy": 0, "res": 0.05, "w": 100, "h": 60}, open(s.d + "/m_meta.json", "w"))
        os.environ.update(FRONTIER_MAP=s.d + "/m", FRONTIER_BL=s.d + "/bl.json", KEEPOUT=s.d + "/none.json", PREFER_MODE="toward",
                          PREFER="3.0 4.8 0.3 2.7", PREFER_ONLY="")
        import importlib, frontier; s.f = importlib.reload(frontier)

    def test_unseen_region_leads_through_door(s):
        r = s.f.plan(1.0, 1.5)
        s.assertIsNotNone(r); wps, L, in_box, m2 = r
        s.assertFalse(in_box); s.assertLess(m2, 2.0); s.assertGreater(wps[-1][0], 2.4)   # frontier at the door, east side

    def test_pruned_path_is_straight_legs(s):
        os.environ["PREFER"] = ""; import importlib, frontier; f = importlib.reload(frontier)
        r = f.plan_to(1.0, 1.0, 1.5, 2.3)   # open room: one straight leg
        s.assertIsNotNone(r); s.assertLessEqual(len(r[0]), 2); s.assertAlmostEqual(r[1], math.hypot(0.5, 1.3), delta=0.15)
        r = f.plan_to(1.0, 1.5, 3.2, 1.5)   # out through the door: few corners, not a cell staircase
        s.assertIsNotNone(r); s.assertLess(len(r[0]), 15)

    def test_mapped_region_counts_floor(s):
        a = np.load(s.d + "/m.npy"); a[5:55, 51:96] = 0; a[5:55, 96] = 100; np.save(s.d + "/m.npy", a)
        r = s.f.plan(1.0, 1.5)
        s.assertTrue(r is None or (not r[2] and r[3] > 2.0))


import escape as ESC
SCANS = json.load(open(os.path.join(os.path.dirname(os.path.abspath(__file__)), "testdata", "escape_scans.json")))


def fix_pts(name):
    v = SCANS[name]; return ESC.scan_points(v["angle_min"], v["inc"], v["ranges"])


def corridor(pts, sign=1):
    """The controller's corridor check (Smooth.ray): clearance from the nose along +x (sign 1) or -x (sign -1)."""
    return min([3.0] + [sign * x - ESC.NOSE for x, y in pts if sign * x > 0 and abs(y) < 0.17])


class TestEscape(unittest.TestCase):
    """Swept-footprint escape on the real lidar scans of run d's wedge (11:32:40) and run c's door jamb (10:17-10:18)."""
    def free(s, pts, plan):
        """After the plan's motion, was every return kept at/above the start floor along the way, and did the closest return gain?"""
        fl = ESC.floor_of(pts); now = min(math.hypot(*p) for p in pts)
        if plan[0] == "turn":
            s.assertGreaterEqual(ESC.turn_clear(pts, plan[1], 120.0, fl), plan[2] - 1e-6); return now
        _, sign, k, l = plan
        for i in range(1, int(round(l / 0.01)) + 1):
            th, tx, ty = ESC._pose_after(k, sign, i * 0.01)
            for x, y in pts:
                if math.hypot(x, y) < 0.55: s.assertGreaterEqual(ESC.sdf(*ESC._moved(x, y, th, tx, ty)), fl - 1e-6)
        return ESC.closest_after(pts, k, sign, l)

    def test_run_d_wedge_corridors_both_blocked_but_escape_found(s):
        pts = fix_pts("d_11_32_40_pinned")
        s.assertLess(corridor(pts, 1), 0.20); s.assertLess(corridor(pts, -1), 0.20)   # why the old logic sat there: both corridors "blocked"
        s.assertLess(ESC.turn_clear(pts, 1), math.radians(10)); s.assertLess(ESC.turn_clear(pts, -1), math.radians(10))   # and no turn is safe
        p = ESC.plan_escape(pts, fwd_ok=True)
        s.assertEqual(p[0], "roll"); s.assertEqual(p[1], 1); s.assertLess(p[2], 0)                  # forward on a right arc: away from the wall on the left
        s.free(pts, p); s.assertTrue(ESC.freed(pts, p[2], p[1], p[3], 0.24, 0.30))                # ends with room to turn or a clear corridor ahead
        p = ESC.plan_escape(pts, fwd_ok=False)                                                      # L8 not clear: back out on the right arc
        s.assertEqual(p[0], "roll"); s.assertEqual(p[1], -1); s.assertGreater(s.free(pts, p), 0.157 + 0.015)

    def test_run_c_doorway_cases(s):
        for name in ("c_10_17_12_doorway", "c_10_17_20_doorway", "c_10_18_20_pinned"):
            pts = fix_pts(name)
            for fwd in (False, True):
                p = ESC.plan_escape(pts, fwd_ok=fwd)
                if name == "c_10_17_20_doorway" and not fwd: s.assertIsNone(p); continue   # jamb behind, deep in contact, rotation drags it (gain < 0), no forward allowed: give up, never rotate
                s.assertIsNotNone(p, (name, fwd)); s.free(pts, p)
        p = ESC.plan_escape(fix_pts("c_10_17_20_doorway"), True); s.assertEqual(p[:2], ("roll", 1))   # rear-left corner on the jamb: roll off forward
        p = ESC.plan_escape(fix_pts("c_10_17_12_doorway")); s.assertEqual(p[0], "turn")               # jamb behind the corner: turn left, arc is clear


    def test_run_f_corner_front_left(s):
        """Run f 12:13:25: a corner 3 cm inside the front-left of the footprint (corridor ahead -0.05), no turn room. The plain 0.1 m
        back-off then spin ended against the corner three times; the plan now rolls until there is turn room or a clear corridor."""
        for name in ("f_01_13_25", "f_01_13_31"):
            pts = fix_pts(name); s.assertLess(corridor(pts, 1), 0.20)
            for fwd in (False, True):
                p = ESC.plan_escape(pts, fwd_ok=fwd); s.assertEqual(p[0], "roll"); s.free(pts, p)
                s.assertTrue(ESC.freed(pts, p[2], p[1], p[3], 0.24, 0.30)); s.assertGreaterEqual(p[3], 0.06)

    def test_run_k_end_never_a_false_pin(s):
        """Run k 16:40:29-16:41:19 (human: Rover was not pinned, it could reverse or rotate). Rear-right return 0.114 m from the lidar (deep in the
        footprint model, rear corridor -0.11), ahead 0.20 m, L8 0.20 m (no forward roll). The old plan gave up ('deep in the model: never rotate') for
        45 s and ended the run; the sweep says 120 deg of rotation either way keeps every return at least as far as now, and turning left frees the
        body by 6 cm, so it must turn left. A ring that rotation drags along, or the c jamb, gain nothing and still give up."""
        for name in ("k_16_40_29", "k_16_40_35_pinned"):
            pts = fix_pts(name); s.assertLess(corridor(pts, -1), 0.0); s.assertLess(ESC.floor_of(pts), -0.04)   # deep (4 cm inside the real body), rear corridor blocked
            s.assertGreater(ESC.turn_clear(pts, 1, 120.0), math.radians(100)); s.assertGreater(ESC.turn_clear(pts, -1, 120.0), math.radians(100))
            for fwd in (False, True):
                p = ESC.plan_escape(pts, fwd_ok=fwd); s.assertIsNotNone(p, (name, fwd)); s.free(pts, p)
            p = ESC.plan_escape(pts, fwd_ok=False)   # with the real body width a back-out on an arc is also swept clear; a turn must be the left one that frees the body
            if p[0] == "turn": s.assertEqual(p[1], 1.0); s.assertGreaterEqual(p[2], math.radians(ESC.MIN_TURN_DEG)); s.assertGreaterEqual(ESC.turn_gain(pts, 1, p[2]), ESC.GAIN_M)
            else: s.assertEqual(p[1], -1); s.assertGreaterEqual(s.free(pts, p), min(math.hypot(*q) for q in pts) + ESC.GAIN_M)   # backs out, swept clear, and gains clearance

    def test_run_b_c_wall_flank_never_a_false_pin(s):
        """Runs 20261211b (22:04:50-22:05:58, live map (-15.35, -16.80)) and 20261211c (22:25:38-22:26:25, (-16.87, -17.01)): Rover stood with a
        surface 12-14 cm from the lidar along its whole right flank (a hanging sheet / wall face), open space to the left, ahead and behind, L8 close
        ahead. With a 17 cm half-width that surface was 5 cm inside the body, every sweep was blocked and the planner gave 'no clear escape' for
        minutes. The real body is 13 cm half-width (it rolls with walls 13-16 cm beside the lidar), the flank is a light contact, and a slow
        back-out or a right turn is found with the L8 blocked (no forward roll)."""
        for name in ("b_20261211_wall_flank_2205", "b_20261211_wall_flank_2205_10", "c_20261211_wall_flank_2226", "c_20261211_wall_flank_2225_38"):
            pts = fix_pts(name)
            s.assertGreater(ESC.floor_of(pts), -0.03, name)                       # touching, not sunk into the body
            s.assertGreater(min(abs(y) for x, y in pts if abs(x) < 0.1), 0.11)    # the flank surface is just outside the real body
            for fwd in (False, True):
                p = ESC.plan_escape(pts, fwd_ok=fwd); s.assertIsNotNone(p, (name, fwd)); s.free(pts, p)
            p = ESC.plan_escape(pts, fwd_ok=False); s.assertTrue(p[0] == "turn" or p[1] == -1, (name, p))   # never forward while L8 is close

    def test_boxed_in_gives_up(s):
        box = [(x / 100, y) for x in range(-14, 15, 2) for y in (-0.14, 0.14)] + [(x, y / 100) for x in (-0.135, 0.135) for y in range(-14, 15, 2)]   # walls 1-2 cm off the real body on all four sides
        s.assertIsNone(ESC.plan_escape(box, True))

    def test_wall_beside_never_turns_into_it(s):
        wall = [(x / 100, 0.157) for x in range(-100, 101, 2)]
        for d in (1, -1): s.assertLess(ESC.turn_clear(wall, d), math.radians(8))



class FailureHandling(unittest.TestCase):
    def test_ok_goal_entries(s):
        bl = [[1.0, 1.0], [5.0, 5.0, 1.5, 100.0]]
        s.assertFalse(ok_goal(1.5, 1.0, bl, now=1e9)); s.assertTrue(ok_goal(1.9, 1.0, bl, now=1e9))      # plain entry: 0.8 m, permanent
        s.assertFalse(ok_goal(6.0, 5.0, bl, now=50.0)); s.assertTrue(ok_goal(6.0, 5.0, bl, now=150.0))   # area ban: 1.5 m until it expires
        s.assertTrue(ok_goal(6.6, 5.0, bl, now=50.0))

    def test_immobility_only_when_unable_to_move(s):
        i = Immobility(60, 0.25, 3)
        s.assertFalse(i.update((0, 0), 0, 0)); s.assertFalse(i.update((0, 0.1), 61, 2))     # still, but only 2 failures
        s.assertTrue(i.update((0, 0.1), 62, 3))
        i = Immobility(60, 0.25, 3); i.update((0, 0), 0, 0); s.assertFalse(i.update((0.5, 0), 70, 5))   # moved: anchor resets, no end
        s.assertFalse(i.update((0.5, 0), 100, 8)); s.assertTrue(i.update((0.5, 0), 131, 8))
        i = Immobility(60, 0.25, 3); i.update((0, 0), 0, 0); s.assertFalse(i.update((0, 0), 30, 9))      # not still long enough

    def test_drive_switch_off_time_does_not_count(s):
        g = GoalProgress(); g.update((0, 0), 4.0, 0)
        g.pause(100.0)                                                      # held stopped by the HA switch for 100 s
        s.assertIsNone(g.stalled(100.0 + 30)); s.assertIsNotNone(g.stalled(100.0 + 46 + 1))   # the 45 s stall clock restarts from the pause, it is not skipped
        i = Immobility(60, 0.25, 3); i.update((0, 0), 0, 0); i.pause(100.0)
        s.assertFalse(i.update((0, 0), 120, 5)); s.assertTrue(i.update((0, 0), 161, 5))


if __name__ == "__main__":
    unittest.main(verbosity=2)
