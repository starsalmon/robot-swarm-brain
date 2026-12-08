#!/usr/bin/env python3
"""Offline tests for explore goal handling and waypoint following (no ROS, no motion): python3 test_explore.py

Replays the three circling episodes of house_full_20261209b (steer log: goal, planned path length every ~20 s) and a
kinematic model of Rover rolling at its measured minimum arc (1.2 m radius, 0.1 m/s) round a doorway corner.
"""
import json, math, os, sys, tempfile, unittest
import numpy as np
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from progress import GoalProgress
from wp_follow import next_wp, needs_face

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


V = 0.10; R = 1.2; W_ROLL = V / R; W_SPIN = math.radians(30); DT = 0.05


def follow(wps, face, t_max=120.0, x=0.0, y=0.0, th=0.0):
    """Kinematic Rover: rolls at V with yaw rate capped at V/R (gentle arcs), steering at the next waypoint; with face=True
    it turns in place when the waypoint is off the rolling arc (needs_face), as rover_smooth_drive does. Returns
    (time to finish or None, wps left, max distance from the path)."""
    wps = [list(w) for w in wps]; t = 0.0; spinning = False
    while t < t_max:
        if face: next_wp(wps, x, y)
        else:
            while wps and math.hypot(wps[0][0] - x, wps[0][1] - y) < 0.35: wps.pop(0)   # before: reached-only
        if not wps: return t, 0
        want = (math.atan2(wps[0][1] - y, wps[0][0] - x) - th + math.pi) % (2 * math.pi) - math.pi
        d = math.hypot(wps[0][0] - x, wps[0][1] - y)
        if face and (spinning or needs_face(want, d, R)):
            spinning = abs(want) > math.radians(15)
            if spinning: th += math.copysign(min(W_SPIN * DT, abs(want)), want); t += DT; continue
        w = max(-W_ROLL, min(W_ROLL, W_ROLL * want / math.radians(40)))
        th += w * DT; x += V * math.cos(th) * DT; y += V * math.sin(th) * DT; t += DT
    return None, len(wps)


DOOR = [(0.6, 0), (1.2, 0), (1.2, 0.6), (1.2, 1.2), (1.2, 1.8)]          # east, then a 90 deg turn north through a doorway
BACK = [(-0.6, 0.0), (-1.2, 0.0)]                                          # goal straight behind (after a replan)


class TestFollow(unittest.TestCase):
    def test_corner_old_orbits(self):
        t, left = follow(DOOR, face=False); self.assertIsNone(t)          # the house_full_20261209b behaviour

    def test_corner_new_finishes(self):
        t, left = follow(DOOR, face=True); self.assertIsNotNone(t); self.assertLess(t, 60)

    def test_behind_new_finishes(self):
        t, _ = follow(BACK, face=True); self.assertIsNotNone(t); self.assertLess(t, 40)

    def test_far_waypoint_rolls(self):   # a waypoint far off the nose is reachable on an arc: no in-place turn
        self.assertFalse(needs_face(math.radians(70), 3.0, R)); self.assertTrue(needs_face(math.radians(70), 0.6, R))
        self.assertFalse(needs_face(math.radians(40), 0.3, R))

    def test_passed_waypoint_dropped(self):
        w = next_wp([[1.0, 0.0], [1.6, 0.0]], 1.3, 0.45); self.assertEqual(w, [[1.6, 0.0]])
        w = next_wp([[1.0, 0.0], [1.6, 0.0]], 0.4, 0.0); self.assertEqual(len(w), 2)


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

    def test_mapped_region_counts_floor(s):
        a = np.load(s.d + "/m.npy"); a[5:55, 51:96] = 0; a[5:55, 96] = 100; np.save(s.d + "/m.npy", a)
        r = s.f.plan(1.0, 1.5)
        s.assertTrue(r is None or (not r[2] and r[3] > 2.0))

if __name__ == "__main__":
    unittest.main(verbosity=2)
