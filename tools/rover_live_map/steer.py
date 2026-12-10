#!/usr/bin/env python3
"""Live steering for rover_smooth_drive: keeps the rover rolling toward reachable frontiers.
Writes /data/swarm/logs/smooth/goal.json (waypoints in map frame) without ever stopping the controller between goals.
usage: steer.py MINUTES   (writes {"mode":"stop"} at the end; touch /data/swarm/logs/smooth/STOP to end early)

Explore: re-plans every REPLAN_S (10 s) on the newest map. Every frontier goal is tracked by its planned path length
(progress.GoalProgress): no path shortening of 0.4 m in STALL_S (45 s), or over its time budget, blacklists the goal
(frontier.py bl, 0.8 m) and the next reachable frontier is taken. Frontiers come from a BFS over the inflated free
space, so every goal has a path.
REGIONS='[{"name":..,"poly":[[x,y],..]},..]' (live map frame; smooth_map_run.sh fills it from maps/lidar/explore_regions/):
rooms to finish first, nearest region first. Inside a region, frontiers in it are taken (nearest its middle); before
the rover has seen it, the reachable frontier nearest its middle leads it there. A region is done once it has at least
REGION_MIN_M2 of mapped floor and no frontier left in it (2 checks), or after REGION_MAX_S. Then nearest frontier.
GOTO="X,Y": drive to that map point first (re-planned every 20 s), then stop and exit (THEN_EXPLORE=1: explore after).
PREFER="region" + PREFER_ONLY=1: explore only frontiers inside the region; end the run when none are left (3 checks).
A goal the rover fails (status fails counter: turn blocked repeatedly or pinned with no escape) is blacklisted (0.8 m) with FAIL_BAN_M (1.5 m) around it for FAIL_BAN_S (300 s); the run only ends when Rover stays within 0.25 m for 60 s through 3 goal failures (progress.Immobility), on STOP, or on the timer.
Obstacle and keep-out checks stay in rover_smooth_drive as usual.
"""
import json, math, os, subprocess, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from progress import GoalProgress, Immobility
G = os.environ.get("GOAL_FILE", "/data/swarm/logs/smooth/goal.json"); S = os.environ.get("STATUS_FILE", "/data/swarm/logs/smooth/status.json"); STOPF = os.environ.get("STOP_FILE", "/data/swarm/logs/smooth/STOP")
CRUISE = float(os.environ.get("CRUISE", "0.25"))
REPLAN_S = float(os.environ.get("REPLAN_S", "10"))
FAIL_BAN_M = float(os.environ.get("FAIL_BAN_M", "1.5")); FAIL_BAN_S = float(os.environ.get("FAIL_BAN_S", "300"))
REGION_MIN_M2 = float(os.environ.get("REGION_MIN_M2", "2.0")); REGION_MAX_S = float(os.environ.get("REGION_MAX_S", "420"))
def sh(*a, prefer=None, mode=None):
    pref = os.environ.get("PREFER", "") if prefer is None else prefer
    only = os.environ.get("PREFER_ONLY", "") if prefer is None else ""
    return subprocess.check_output(["docker", "exec", "-e", "PREFER=" + pref, "-e", "PREFER_ONLY=" + only, "-e", "PREFER_MODE=" + (mode or ""),
                                    "rover-lidar-slam"] + list(a), timeout=30)
def mp(): return json.loads(sh("cat", "/tmp/mpose.json"))
def put(g): json.dump(g, open(G + ".tmp", "w")); os.replace(G + ".tmp", G)
def log(*a): print(time.strftime("%H:%M:%S"), *a, flush=True)
def status():
    try: return json.load(open(S))
    except Exception: return {}
end = 0.0
GOTO = os.environ.get("GOTO", "")
PREFER_ONLY = os.environ.get("PREFER_ONLY", "") == "1"   # with PREFER: frontiers only inside the region; end when none left
REGIONS = json.loads(os.environ.get("REGIONS", "") or "[]")
for r in REGIONS: r.update(done=False, t0=None, none=0)
def poly_str(r): return " ".join(f"{v:.2f}" for q in r["poly"] for v in q)
def centre(r): return sum(q[0] for q in r["poly"]) / len(r["poly"]), sum(q[1] for q in r["poly"]) / len(r["poly"])
def goto(tx, ty):
    best = 9e9; t_b = time.time(); stalls = 0; t_plan = 0
    while time.time() < end and not os.path.exists(STOPF):
        time.sleep(1.0)
        try: p = mp()
        except Exception as e: log("no pose", e); continue
        d = math.hypot(tx - p["x"], ty - p["y"]); now = time.time()
        if d < 0.6: log(f"goto {tx:.2f},{ty:.2f} reached ({d:.2f} m) pose {p['x']:.2f},{p['y']:.2f}"); return True
        if d < best - 0.25: best = d; t_b = now
        if now - t_b > 25:
            stalls += 1; t_b = now; best = d; t_plan = 0; log(f"goto stall {stalls} at {d:.1f} m ({status().get('why')})")
            if stalls >= 3: log("goto: giving up"); return False
        if now - t_plan < 20: continue
        r = json.loads(sh("python3", "/tmp/frontier.py", "to", str(p["x"]), str(p["y"]), str(tx), str(ty)))
        if r is None: log("goto: no path"); return False
        put({"mode": "wps", "wps": r[0], "v": CRUISE}); t_plan = now
        log(f"goto {tx:.2f},{ty:.2f} path {r[1]:.1f} m | pose {p['x']:.2f},{p['y']:.2f}")
    return False
def region_plan(p, now):
    """Plan inside the nearest unfinished region; None when no region is left."""
    while True:
        todo = [r for r in REGIONS if not r["done"]]
        if not todo: return None
        reg = min(todo, key=lambda r: math.hypot(centre(r)[0] - p["x"], centre(r)[1] - p["y"]))
        if reg["t0"] is None: reg["t0"] = now; log(f"region {reg['name']}: start")
        if now - reg["t0"] > REGION_MAX_S: reg["done"] = True; log(f"region {reg['name']}: time budget used, moving on"); continue
        r = json.loads(sh("python3", "/tmp/frontier.py", str(p["x"]), str(p["y"]), prefer=poly_str(reg), mode="toward"))
        if r is None: r = json.loads(sh("python3", "/tmp/frontier.py", str(p["x"]), str(p["y"]), "3", prefer=poly_str(reg), mode="toward"))
        if r is not None and (r[2] or r[3] < REGION_MIN_M2): reg["none"] = 0; return r, reg
        reg["none"] += 1
        log(f"region {reg['name']}: no frontier inside ({reg['none']}/2, {0 if r is None else r[3]:.1f} m2 mapped)")
        if reg["none"] >= 2: reg["done"] = True; log(f"region {reg['name']}: done"); continue
        return (r, reg) if r is not None else (None, None)
def main(minutes=None):
    global end
    end = time.time() + 60 * (float(sys.argv[1]) if minutes is None and len(sys.argv) > 1 else float(minutes if minutes is not None else 45))
    prog = GoalProgress(); goal = None; t_plan = 0; t_gap = 0; n_done = 0; fails_seen = 0; imm = Immobility(); n_fail = 0; t_last = time.time()
    try:
        if GOTO:
            ok = goto(*map(float, GOTO.split(",")))
            if not (ok and os.environ.get("THEN_EXPLORE")): end = 0   # THEN_EXPLORE=1: keep exploring after reaching GOTO
        while time.time() < end and not os.path.exists(STOPF):
            time.sleep(1.0)
            try: p = mp()
            except Exception as e: log("no pose", e); continue
            st = status(); now = time.time(); dt_loop = now - t_last; t_last = now
            if str(st.get("why", "")).startswith("stop: drive switch off"):   # HA drive switch off: Rover is held stopped, so nothing stalls or fails; the timers wait
                prog.pause(dt_loop); imm.pause(dt_loop); t_plan += dt_loop; t_gap += dt_loop if t_gap else 0; continue
            nf = int(st.get("fails", 0))
            if nf > fails_seen:   # rover_smooth_drive failed the goal (turn blocked / pinned repeatedly): blacklist it and the area, take another
                n_fail += nf - fails_seen; fails_seen = nf
                if goal is not None:
                    log(f"rover failed goal {goal[0]:.2f},{goal[1]:.2f} ({st.get('fail_why')}): blacklisting it and {FAIL_BAN_M:.1f} m around it for {FAIL_BAN_S:.0f} s")
                    sh("python3", "/tmp/frontier.py", "bl", str(goal[0]), str(goal[1])); sh("python3", "/tmp/frontier.py", "bl", str(goal[0]), str(goal[1]), str(FAIL_BAN_M), str(FAIL_BAN_S))
                    goal = None; prog.clear()
                else: log(f"rover failed with no goal set ({st.get('fail_why')})")
                t_gap = 0
            if imm.update((p["x"], p["y"]), now, n_fail):   # no goal failure ends the run by itself; only being unable to move at all does
                log(f"rover unable to move: {n_fail} goal failures, still within {imm.move_m} m for {imm.still_s:.0f} s: ending run"); open(STOPF, "a").close(); break
            if goal is not None:
                why = prog.stalled(now)
                if why:
                    log(f"no progress to {goal[0]:.2f},{goal[1]:.2f} ({why}; {st.get('why')}), blacklisting")
                    sh("python3", "/tmp/frontier.py", "bl", str(goal[0]), str(goal[1])); goal = None; prog.clear()
                elif st.get("mode") == "wps" and st.get("wps_left", 1) == 0: goal = None   # reached: next frontier now
                elif now - t_plan < REPLAN_S: continue
            if t_gap and now - t_gap < 15: continue
            r = None; reg = None
            if REGIONS:
                rr = region_plan(p, now)
                if rr is not None:
                    r, reg = rr
            if r is None:
                r = json.loads(sh("python3", "/tmp/frontier.py", str(p["x"]), str(p["y"])))
                if r is None: r = json.loads(sh("python3", "/tmp/frontier.py", str(p["x"]), str(p["y"]), "3"))   # tight spot: thinner inflation
            if r is None and PREFER_ONLY:
                n_done += 1; log(f"no frontier in the preferred region ({n_done}/3)")
                if n_done >= 3: log("preferred region done: ending run"); break
                put({"mode": "stop"}); t_gap = now; goal = None; continue
            if r is None:
                log("no frontier: gap-follow 15 s"); put({"mode": "gap", "v": CRUISE}); t_gap = now; goal = None; continue
            wps, L = r[0], r[1]; t_gap = 0; n_done = 0
            new = tuple(wps[-1])
            if prog.update(new, L, now) != "same":
                log(f"goal {new[0]:.2f},{new[1]:.2f} path {L:.1f} m{' [' + reg['name'] + ']' if reg else ''} | pose {p['x']:.2f},{p['y']:.2f} | odo {st.get('odo')} v {st.get('v')} {st.get('why')}")
            else: log(f"  replan {new[0]:.2f},{new[1]:.2f} path {L:.1f} m (best {prog.best:.1f})")
            goal = new; t_plan = now
            put({"mode": "wps", "wps": wps, "v": CRUISE})
    finally:
        put({"mode": "stop"}); log("steer end, goal=stop", status().get("odo"))


if __name__ == "__main__":
    main()
