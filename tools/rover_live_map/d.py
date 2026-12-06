#!/usr/bin/env python3
import sys; sys.path.insert(0, "/data/swarm/work/rover-map-20261207")
# d.py CMD...: "fwd V T [W]" "turn DEG" "go T BIAS" "look" "wait S" "mp" "face X Y" "to X Y" "topx PX PY" "facepx PX PY" "scan360"
import json, socket, sys, time, math, os, struct, subprocess, re
D = "/data/swarm/work/rover-map-20261207"; ST = D + "/odo.json"
L = "/data/swarm/robot-swarm-brain/maps/lidar/house_live_20261207b_live"
st = json.load(open(ST)) if os.path.exists(ST) else {"m": 0.0, "last": None}
def call(j):
    sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); sk.settimeout(30)
    sk.sendto(json.dumps(j).encode(), ("127.0.0.1", 8112)); return json.loads(sk.recvfrom(16384)[0])
def mp():
    return json.loads(subprocess.check_output(["docker", "exec", "rover-lidar-slam", "cat", "/tmp/mpose.json"]))
def px2m(px, py):
    txt = open(L + ".txt").read()
    W, H = map(int, re.search(r"map (\d+)x(\d+)", txt).groups()); ox, oy = map(float, re.search(r"origin \(([-\d.]+), ([-\d.]+)\)", txt).groups())
    with open(L + ".png", "rb") as f: f.read(16); iw, ih = struct.unpack(">II", f.read(8))
    s = min(1.0, 1024 / max(iw, ih)) * iw / W
    return ox + (px / s) * 0.05, oy + (H - py / s) * 0.05
def rot_to(tgt):
    for i in range(14):
        e = wrap(tgt - mp()["yaw"])
        if abs(e) < 10: print(f"   rot ok err {e:.0f}"); return
        t = max(0.12, min(0.32, 0.08 + abs(e) / 170))
        r = call({"op": "fwd", "v": 0.0, "t": t, "w": math.copysign(0.5, e)})
        if r.get("res") != "done" and "stale" in str(r.get("res")): print("   (stale, retry)"); time.sleep(0.8); continue
        if r.get("res") != "done": print("rot stopped", r.get("res")); return
        time.sleep(0.5)
    print(f"   rot gave up err {e:.0f}")
def m2px(x, y):
    txt = open(L + ".txt").read()
    W, H = map(int, re.search(r"map (\d+)x(\d+)", txt).groups()); ox, oy = map(float, re.search(r"origin \(([-\d.]+), ([-\d.]+)\)", txt).groups())
    with open(L + ".png", "rb") as f: f.read(16); iw, ih = struct.unpack(">II", f.read(8))
    s = min(1.0, 1024 / max(iw, ih)) * iw / W
    return round((x - ox) / 0.05 * s), round((H - (y - oy) / 0.05) * s)
def run_to(tx, ty):
    for _ in range(14):
        p = mp(); dist = math.hypot(tx - p["x"], ty - p["y"])
        if dist < 0.3: return True
        want = math.degrees(math.atan2(ty - p["y"], tx - p["x"])); e = wrap(want - p["yaw"])
        if abs(e) > 15: rot_to(want); time.sleep(0.5); continue
        v = 0.15 if dist > 0.8 else 0.10
        r = call({"op": "fwd", "v": v, "t": min(3.0, dist / (v * 1.4) + 0.1), "w": 0.0}); show(f"to {dist:.1f}m e{e:.0f}", r)
        if r.get("res") != "done" and "stale" in str(r.get("res")): print("   (stale, retry)"); time.sleep(0.8); continue
        if r.get("res") != "done": print("STOPPED:", r.get("res")); return False
        time.sleep(0.3)
    return False
def wrap(a): return (a + 180) % 360 - 180
def show(c, r):
    p = r.get("pose")
    if p and st["last"]:
        d = math.hypot(p[0] - st["last"][0], p[1] - st["last"][1])
        if d < 5: st["m"] += d
    if p: st["last"] = p
    print(f"{c:>14} | {r.get('res')} | ahead {r.get('ahead')} behind {r.get('behind')} | sec {r.get('sec')} | dt {r.get('dticks')} trn {r.get('turned')} | b {r.get('batt')} ev {r.get('ev')[-1:] if r.get('ev') else ''}")
def run(c):
    a = c.split(); op = a[0]
    if op == "wait": time.sleep(float(a[1])); return
    if op == "mp":
        p = mp(); print("map", {k: round(v, 2) for k, v in p.items() if k != "t"}, "px", m2px(p["x"], p["y"]), "start px", m2px(0, 0)); return
    if op in ("topx", "facepx"):
        x, y = px2m(float(a[1]), float(a[2])); print(f"px->map {x:.2f},{y:.2f}"); return run(f"{op[:-2]} {x} {y}")
    if op == "rot":
        y0 = mp()["yaw"]; tgt = y0 + float(a[1]); return rot_to(tgt)
    if op == "head":
        return rot_to(float(a[1]))
    if op == "face":
        p = mp(); want = math.degrees(math.atan2(float(a[2]) - p["y"], float(a[1]) - p["x"])); return rot_to(want)
        return
    if op == "to":
        run_to(float(a[1]), float(a[2])); return
    if op == "to_old":
        tx, ty = float(a[1]), float(a[2]); run(f"face {tx} {ty}")
        for _ in range(12):
            p = mp(); dist = math.hypot(tx - p["x"], ty - p["y"])
            if dist < 0.3: print(f"arrived ({dist:.2f} m)"); return
            want = math.degrees(math.atan2(ty - p["y"], tx - p["x"])); e = wrap(want - p["yaw"])
            if abs(e) > 15: run(f"face {tx} {ty}"); time.sleep(0.6); continue
            v = 0.15 if dist > 0.8 else 0.10
            r = call({"op": "fwd", "v": v, "t": min(3.0, dist / (v * 1.4) + 0.1), "w": 0.0}); show(f"to {dist:.1f}m e{e:.0f}", r)
            if r.get("res") != "done": print("STOPPED:", r.get("res")); return
            time.sleep(0.3)
        return
    if op in ("frontier", "explore"):
        p = mp(); r = json.loads(subprocess.check_output(["docker", "exec", "rover-lidar-slam", "python3", "/tmp/frontier.py", str(p["x"]), str(p["y"])]))
        if r is None: print("no frontier"); return
        wps, L = r; print(f"frontier {wps[-1][0]:.2f},{wps[-1][1]:.2f} path {L:.1f} m px {m2px(*wps[-1])} wps {len(wps)}")
        if op == "frontier": return
        for (x, y) in wps:
            ok = run_to(x, y)
            if not ok:
                rb = call({"op": "fwd", "v": -0.10, "t": 2.0, "w": 0.0}); show("backoff", rb); time.sleep(0.8)
                ok = run_to(x, y)
            if not ok: subprocess.call(["docker", "exec", "rover-lidar-slam", "python3", "/tmp/frontier.py", "bl", str(wps[-1][0]), str(wps[-1][1])]); print("blacklisted"); return
        time.sleep(1.0); return
    if op == "scan360":
        y = mp()["yaw"]
        for k in range(1, 5): rot_to(y + 90 * k); time.sleep(1.0)
        return
    j = {"op": op}
    if op == "fwd": j.update(v=float(a[1]), t=float(a[2]), w=float(a[3]) if len(a) > 3 else 0.0)
    elif op == "turn": j["deg"] = float(a[1])
    elif op == "go": j.update(t=float(a[1]) if len(a) > 1 else 8.0, bias=float(a[2]) if len(a) > 2 else 0.0)
    r = call(j); show(c, r)
    if op == "look": print("  wld", r.get("wld"), "tof", r.get("tof"))
    if op != "look": time.sleep(0.8)
try:
    for c in sys.argv[1:]: run(c)
finally:
    json.dump(st, open(ST, "w"))
    try: p = mp(); print(f"odo {st['m']:.1f} m | map pose {p['x']:.2f},{p['y']:.2f} yaw {p['yaw']:.0f}")
    except Exception as e: print("odo", round(st["m"], 1), e)
