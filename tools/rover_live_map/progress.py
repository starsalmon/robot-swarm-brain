"""Per-goal progress tracking for steer.py (no motion here; pure logic, unit-tested in test_explore.py).

Progress is the planner's remaining path length to the goal, not the straight-line distance: circling near a goal
behind a wall can shrink the straight-line distance while the path never gets shorter. A goal keeps its identity
across re-plans while it stays within SAME_M of where it was first set (frontier goals creep as the map grows), so
the 10 s re-plans never reset the stall timer.
"""
import math


class GoalProgress:
    def __init__(s, stall_s=45.0, min_gain=0.4, same_m=0.8, budget_s=60.0, budget_per_m=25.0):
        s.stall_s = stall_s; s.min_gain = min_gain; s.same_m = same_m
        s.budget_s = budget_s; s.budget_per_m = budget_per_m
        s.goal = None; s.hist = []   # recent goals: an oscillating choice between two goals keeps both timers

    def same(s, g):
        return s.goal is not None and math.hypot(g[0] - s.goal[0], g[1] - s.goal[1]) <= s.same_m

    def update(s, g, path_m, now):
        """A fresh plan to goal g (path_m long). Returns 'new' for a new goal, else 'same'."""
        if not s.same(g):
            s.stash(now)
            old = [h for h in s.hist if math.hypot(g[0] - h["goal"][0], g[1] - h["goal"][1]) <= s.same_m]
            if old:   # back to a goal tracked in the last HIST_S: carry on with its timers
                h = old[-1]; s.hist.remove(h)
                s.goal = tuple(g); s.t0, s.best, s.t_best, s.deadline = h["t0"], h["best"], h["t_best"], h["deadline"]
                if path_m < s.best - s.min_gain: s.best = path_m; s.t_best = now
                return "back"
            s.goal = tuple(g); s.t0 = now; s.best = path_m; s.t_best = now
            s.deadline = now + s.budget_s + s.budget_per_m * path_m
            return "new"
        if path_m < s.best - s.min_gain: s.best = path_m; s.t_best = now
        return "same"

    def stalled(s, now):
        """None while progressing, else the reason to give up on this goal."""
        if s.goal is None: return None
        if now - s.t_best > s.stall_s: return f"path not shorter than {s.best:.1f} m for {now - s.t_best:.0f} s"
        if now > s.deadline: return f"over the {s.deadline - s.t0:.0f} s budget"
        return None

    HIST_S = 180.0

    def stash(s, now):
        s.hist = [h for h in s.hist if now - h["t"] < s.HIST_S]
        if s.goal is not None:
            s.hist.append(dict(goal=s.goal, t0=s.t0, best=s.best, t_best=s.t_best, deadline=s.deadline, t=now))

    def clear(s):
        """Goal given up (blacklisted): forget it."""
        s.goal = None

    def pause(s, dt):
        """Rover is held stopped from outside (HA drive switch off) for dt s: that time does not count against any goal."""
        if s.goal is not None: s.t0 += dt; s.t_best += dt; s.deadline += dt
        for h in s.hist: h["t0"] += dt; h["t_best"] += dt; h["deadline"] += dt; h["t"] += dt


class Immobility:
    """Run-ending condition for steer.py: Rover is truly unable to move. Not one goal failing (that only blacklists the goal):
    it has stayed within MOVE_M of one spot for STILL_S while MIN_FAILS goals failed there."""
    def __init__(s, still_s=60.0, move_m=0.25, min_fails=3):
        s.still_s = still_s; s.move_m = move_m; s.min_fails = min_fails; s.anchor = None; s.t0 = 0.0; s.f0 = 0

    def update(s, pos, now, fails):
        if s.anchor is None or math.hypot(pos[0] - s.anchor[0], pos[1] - s.anchor[1]) > s.move_m:
            s.anchor = tuple(pos); s.t0 = now; s.f0 = fails; return False
        return now - s.t0 >= s.still_s and fails - s.f0 >= s.min_fails

    def pause(s, dt):
        """Held stopped from outside (HA drive switch off) for dt s: not time spent unable to move."""
        s.t0 += dt
