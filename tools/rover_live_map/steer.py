#!/usr/bin/env python3
"""Live steering for rover_smooth_drive: keeps the rover rolling toward the nearest reachable frontier.
Writes /data/swarm/logs/smooth/goal.json (waypoints in map frame) without ever stopping the controller between goals.
usage: steer.py MINUTES   (writes {"mode":"stop"} at the end; touch /data/swarm/logs/smooth/STOP to end early)
GOTO="X,Y": drive to that map point instead of exploring (re-planned every 20 s), then stop and exit (THEN_EXPLORE=1: explore after).
PREFER="region" + PREFER_ONLY=1: explore only frontiers inside the region; end the run when none are left (3 checks). Gives up after
3 stalls of 25 s. Obstacle and keep-out checks stay in rover_smooth_drive as usual.
"""
import json, math, os, subprocess, sys, time
G = "/data/swarm/logs/smooth/goal.json"; S = "/data/swarm/logs/smooth/status.json"; STOPF = "/data/swarm/logs/smooth/STOP"
CRUISE = float(os.environ.get("CRUISE", "0.13"))
def sh(*a): return subprocess.check_output(["docker", "exec", "-e", "PREFER=" + os.environ.get("PREFER", ""), "-e", "PREFER_ONLY=" + os.environ.get("PREFER_ONLY", ""), "rover-lidar-slam"] + list(a), timeout=30)
def mp(): return json.loads(sh("cat", "/tmp/mpose.json"))
def put(g): json.dump(g, open(G + ".tmp", "w")); os.replace(G + ".tmp", G)
def log(*a): print(time.strftime("%H:%M:%S"), *a, flush=True)
def status():
    try: return json.load(open(S))
    except Exception: return {}
end = time.time() + 60 * float(sys.argv[1]) if len(sys.argv) > 1 else time.time() + 2700
goal = None; t_goal = 0; best_d = 9e9; t_best = 0; t_gap = 0
GOTO = os.environ.get("GOTO", "")
PREFER_ONLY = os.environ.get("PREFER_ONLY", "") == "1"   # with PREFER: frontiers only inside the region; end when none left
n_done = 0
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
try:
    if GOTO:
        ok = goto(*map(float, GOTO.split(",")))
        if not (ok and os.environ.get("THEN_EXPLORE")): end = 0   # THEN_EXPLORE=1: keep exploring after reaching GOTO
    while time.time() < end and not os.path.exists(STOPF):
        time.sleep(1.0)
        try: p = mp()
        except Exception as e: log("no pose", e); continue
        st = status(); now = time.time()
        if any("stuck: gave up" in e for e in st.get("ev", [])):   # rover_smooth_drive exhausted its escapes: end, never loop
            log("rover reports stuck (escapes exhausted): ending run"); open(STOPF, "a").close(); break
        if goal is not None:
            d = math.hypot(goal[0] - p["x"], goal[1] - p["y"])
            if d < best_d - 0.25: best_d = d; t_best = now
            stuck = now - t_best > 25
            done = st.get("mode") == "wps" and st.get("wps_left", 1) == 0
            if stuck:
                log(f"no progress to {goal[0]:.2f},{goal[1]:.2f} ({d:.1f} m left, {st.get('why')}), blacklisting")
                sh("python3", "/tmp/frontier.py", "bl", str(goal[0]), str(goal[1])); goal = None
            elif done or now - t_goal > 20: goal = None   # reached, or replan on the newer map
            else: continue
        if t_gap and now - t_gap < 15: continue
        r = json.loads(sh("python3", "/tmp/frontier.py", str(p["x"]), str(p["y"])))
        if r is None: r = json.loads(sh("python3", "/tmp/frontier.py", str(p["x"]), str(p["y"]), "3"))   # tight spot: thinner inflation
        if r is None and PREFER_ONLY:
            n_done += 1; log(f"no frontier in the preferred region ({n_done}/3)")
            if n_done >= 3: log("preferred region done: ending run"); break
            put({"mode": "stop"}); t_gap = now; goal = None; continue
        if r is None:
            log("no frontier: gap-follow 15 s"); put({"mode": "gap", "v": CRUISE}); t_gap = now; goal = None; continue
        wps, L = r; t_gap = 0; n_done = 0
        new = tuple(wps[-1])
        if goal is None or math.hypot(new[0] - goal[0], new[1] - goal[1]) > 0.5:
            best_d = 9e9; t_best = now
            log(f"goal {new[0]:.2f},{new[1]:.2f} path {L:.1f} m | pose {p['x']:.2f},{p['y']:.2f} | odo {st.get('odo')} v {st.get('v')} {st.get('why')}")
        goal = new; t_goal = now
        put({"mode": "wps", "wps": wps, "v": CRUISE})
finally:
    put({"mode": "stop"}); log("steer end, goal=stop", status().get("odo"))
