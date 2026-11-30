#!/usr/bin/env python3
"""Rover pilot daemon (2026-11-30): real-time manual exploration driven by the assistant, one short command at a time.

UDP JSON on 127.0.0.1:8112 (pilot.py is the CLI). Commands:
  {"op":"fwd","v":0.15,"t":1.5}       drive (v<0 = reverse), optional "w" for an arc. t capped at 3 s.
  {"op":"turn","deg":45}               turn in place by angle (+ = left/CCW) using EKF yaw, 6 s cap
  {"op":"stop"} {"op":"look"} {"op":"say","text":"..."}
Reply: compact sensor summary + saved snapshot path.
Safety at 20 Hz on the NUC: forward stops if the lidar corridor ahead < STOP_M or L8 centre < L8_STOP_M; reverse stops
if lidar behind < STOP_M; any bump/stall stops; stale sensors stop. Idle = zero /cmd_vel. Never touches /fleet/allow_drive.
"""
import json, math, os, socket, threading, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CompressedImage, LaserScan, Range
from std_msgs.msg import Bool, Float32, Float32MultiArray, Int32, String

E = lambda k, d: type(d)(os.environ.get(k, d))
STOP_M = E("STOP_M", 0.30)       # lidar clearance from the body edge
L8_STOP_M = E("L8_STOP_M", 0.15)
NOSE = 0.12; HALF_W = 0.17; SELF_M = 0.12
SNAP_DIR = E("SNAP_DIR", "/logs/pilot")
TURN_W = E("TURN_W", 0.9)


def yaw_of(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Pilot(Node):
    def __init__(s):
        super().__init__("rover_pilot")
        s.scan = None; s.t_scan = -1e9; s.cols = None; s.t_cols = -1e9; s.tof = {}; s.pose = None; s.t_pose = -1e9
        s.ticks = [0, 0]; s.batt = None; s.img = None; s.t_img = -1e9; s.bump_t = -1e9; s.events = []
        s.cmd = None; s.lock = threading.Lock(); s.done = threading.Event(); s.result = ""
        q = qos_profile_sensor_data
        s.create_subscription(LaserScan, "/rover/scan", s.on_scan, q)
        s.create_subscription(Float32MultiArray, "/rover/tof/l8_cols", s.on_cols, q)
        for n in ("front", "front_left", "front_right", "left", "right"):
            s.create_subscription(Range, f"/rover/tof/{n}", lambda m, n=n: s.tof.__setitem__(n, (m.range, time.monotonic())), q)
        s.create_subscription(Odometry, "/odometry/filtered", s.on_pose, 10)
        s.create_subscription(Int32, "/rover/wheel/left_ticks_signed", lambda m: s.ticks.__setitem__(0, m.data), q)
        s.create_subscription(Int32, "/rover/wheel/right_ticks_signed", lambda m: s.ticks.__setitem__(1, m.data), q)
        s.create_subscription(Float32, "/rover/battery/voltage", lambda m: setattr(s, "batt", m.data), q)
        s.create_subscription(Bool, "/rover/bump", lambda m: m.data and s.on_ev("bump"), 10)
        s.create_subscription(Bool, "/rover/stall", lambda m: m.data and s.on_ev("stall"), 10)
        s.create_subscription(CompressedImage, "/rover/camera/image_raw/compressed", s.on_img, q)
        s.pcmd = s.create_publisher(Twist, "/cmd_vel", 10)
        s.pses = s.create_publisher(Bool, "/rover/session", 10)
        s.psay = s.create_publisher(String, "/rover/speech/say", 10)
        os.makedirs(SNAP_DIR, exist_ok=True)
        s.create_timer(0.05, s.step)
        s.get_logger().info("rover_pilot up on udp 127.0.0.1:8112")

    def on_scan(s, m): s.scan = m; s.t_scan = time.monotonic()
    def on_cols(s, m): s.cols = list(m.data); s.t_cols = time.monotonic()
    def on_pose(s, m): s.pose = (m.pose.pose.position.x, m.pose.pose.position.y, yaw_of(m.pose.pose.orientation)); s.t_pose = time.monotonic()
    def on_img(s, m): s.img = m; s.t_img = time.monotonic()
    def on_ev(s, k): s.bump_t = time.monotonic(); s.events.append((time.strftime("%H:%M:%S"), k))

    # ---- geometry ----
    def pts(s):
        m = s.scan
        if m is None: return []
        out = []
        for i, r in enumerate(m.ranges):
            if not (math.isfinite(r) and r > SELF_M and r < m.range_max): continue
            a = m.angle_min + i * m.angle_increment
            out.append((r * math.cos(a), r * math.sin(a), r, a))
        return out

    def corridor(s, sign):
        """Clearance from the nose (sign=+1) or tail (sign=-1) along the body corridor, m."""
        best = 9.0
        for x, y, r, a in s.pts():
            if abs(y) < HALF_W and sign * x > 0:
                d = sign * x - NOSE
                if d < best: best = d
        return best

    def ray_clear(s, h, pts):
        """Clearance along a body-wide corridor at relative angle h (rad), from the nose."""
        ch, sh = math.cos(-h), math.sin(-h); best = 3.0
        for x, y, r, a in pts:
            xr = x * ch - y * sh; yr = x * sh + y * ch
            if xr > 0 and abs(yr) < HALF_W:
                best = min(best, xr - NOSE)
        return best

    def sectors(s):
        names = ["F", "FL", "L", "BL", "B", "BR", "R", "FR"]   # 45 deg each, + = left
        best = {n: 9.0 for n in names}
        for x, y, r, a in s.pts():
            k = int(((math.degrees(a) + 22.5) % 360) // 45)
            best[names[k]] = min(best[names[k]], r)
        return {k: round(v, 2) for k, v in best.items()}

    def world(s):
        """World-frame (odom yaw) 30 deg bins: lower-quartile range, so a doorway shows as a long value."""
        if s.pose is None: return None
        bins = {}
        for x, y, r, a in s.pts():
            b = int(((math.degrees(a + s.pose[2]) + 15) % 360) // 30) * 30
            bins.setdefault(b, []).append(r)
        return {b: round(sorted(v)[len(v) // 4], 1) for b, v in sorted(bins.items())}

    def l8_centre(s):
        if s.cols is None or time.monotonic() - s.t_cols > 0.6 or len(s.cols) != 8: return None
        v = [c for c in s.cols[2:6] if c > 0.02]
        return min(v) if v else None

    # ---- control ----
    def step(s):
        now = time.monotonic(); tw = Twist(); active = False
        with s.lock: c = s.cmd
        if c is not None:
            why = None
            if now > c["t_end"]: why = "done"
            elif s.bump_t > c["t0"]: why = "bump/stall"
            elif now - s.t_scan > 0.6: why = "lidar stale"
            elif c["op"] == "fwd":
                v = c["v"]
                if v > 0:
                    ca = s.corridor(1); l8 = s.l8_centre()
                    if ca < STOP_M: why = f"safety: lidar ahead {ca:.2f} m"
                    elif l8 is not None and l8 < L8_STOP_M: why = f"safety: L8 ahead {l8:.2f} m"
                elif v < 0:
                    cb = s.corridor(-1)
                    if cb < STOP_M: why = f"safety: lidar behind {cb:.2f} m"
                if why is None: tw.linear.x = v; tw.angular.z = c.get("w", 0.0); active = True
            elif c["op"] == "go":
                pts = s.pts(); ca = s.corridor(1)
                want = c.get("bias", 0)
                if s.pose is not None and c.get("yaw0") is not None:
                    want = max(-60, min(60, want - math.degrees(wrap(s.pose[2] - c["yaw0"]))))
                best = None
                for d in range(-50, 51, 10):
                    cl = s.ray_clear(math.radians(d), pts)
                    sc = min(cl, 1.5) - 0.008 * abs(d - want)
                    if best is None or sc > best[0]: best = (sc, d, cl)
                if ca < STOP_M and best[2] < 0.45: why = f"blocked: ahead {ca:.2f} m, best gap {best[2]:.2f} m"
                elif best[2] < 0.45: why = f"blocked: no gap within 50 deg (best {best[2]:.2f} m)"
                else:
                    d = best[1]
                    w = max(-0.8, min(0.8, 1.6 * math.radians(d)))
                    v = 0.16 if best[2] > 0.9 and abs(d) <= 20 else 0.10
                    if ca < STOP_M: v = 0.0; w = math.copysign(0.7, d if d else 1)
                    tw.linear.x = v; tw.angular.z = w; active = True; c["steer"] = d
            elif c["op"] == "turn":
                if s.pose is None or now - s.t_pose > 0.6: why = "yaw stale"
                else:
                    turned = wrap(s.pose[2] - c["yaw_last"]); c["acc"] += turned; c["yaw_last"] = s.pose[2]
                    rem = c["target"] - c["acc"]
                    if abs(rem) < math.radians(8): why = "done"
                    else:
                        w = math.copysign(TURN_W if abs(rem) > math.radians(30) else 0.6, rem)
                        tw.angular.z = w; active = True
            if why is not None:
                with s.lock: s.cmd = None
                c["why"] = why; s.finish(c)
        b = Bool(); b.data = active
        s.pcmd.publish(tw); s.pses.publish(b)

    def finish(s, c):
        def later():
            time.sleep(0.6)                                         # let it coast and the sensors catch up
            s.result = json.dumps(s.summary(c)); s.done.set()
        threading.Thread(target=later, daemon=True).start()

    def snap(s):
        if s.img is None or time.monotonic() - s.t_img > 2.0: return None
        fn = os.path.join(SNAP_DIR, time.strftime("%H%M%S") + ".jpg")
        with open(fn, "wb") as f: f.write(bytes(s.img.data))
        with open(os.path.join(SNAP_DIR, "last.jpg"), "wb") as f: f.write(bytes(s.img.data))
        return fn

    def summary(s, c=None):
        now = time.monotonic()
        tof = {k: (round(r, 2) if now - t < 0.6 and r > 0.02 else None) for k, (r, t) in s.tof.items()}
        d = dict(t=time.strftime("%H:%M:%S"), res=None if c is None else c.get("why"),
                 sec=s.sectors() if now - s.t_scan < 1 else "stale", wld=s.world(), ahead=round(s.corridor(1), 2), behind=round(s.corridor(-1), 2),
                 tof=tof,
                 pose=None if s.pose is None else [round(s.pose[0], 2), round(s.pose[1], 2), round(math.degrees(s.pose[2]))],
                 dticks=None if c is None else [s.ticks[0] - c["tk"][0], s.ticks[1] - c["tk"][1]],
                 batt=None if s.batt is None else round(s.batt, 2), ev=s.events[-3:], snap=s.snap())
        if c is not None and c["op"] == "turn": d["turned"] = round(math.degrees(c["acc"]))
        return d

    def submit(s, j):
        op = j.get("op")
        if op == "say":
            m = String(); m.data = j.get("text", ""); s.psay.publish(m); return json.dumps(dict(said=m.data))
        if op == "look": return json.dumps(s.summary())
        if op == "stop":
            with s.lock: s.cmd = None
            return json.dumps(s.summary({"op": "stop", "why": "stopped", "tk": list(s.ticks)}))
        now = time.monotonic()
        c = dict(op=op, t0=now, tk=list(s.ticks))
        if op == "fwd":
            c.update(v=max(-0.25, min(0.30, float(j.get("v", 0.15)))), w=max(-1.2, min(1.2, float(j.get("w", 0.0)))),
                     t_end=now + max(0.1, min(3.0, float(j.get("t", 1.0)))))
        elif op == "go":
            c.update(t_end=now + max(1.0, min(20.0, float(j.get("t", 8.0)))), bias=float(j.get("bias", 0.0)), yaw0=None if s.pose is None else s.pose[2])
        elif op == "turn":
            if s.pose is None: return json.dumps(dict(err="no yaw"))
            c.update(target=math.radians(float(j.get("deg", 45))), acc=0.0, yaw_last=s.pose[2], t_end=now + 6.0)
        else:
            return json.dumps(dict(err="bad op"))
        if op == "fwd" and ((c["v"] > 0 and s.corridor(1) < STOP_M + 0.05) or (c["v"] < 0 and s.corridor(-1) < STOP_M + 0.05)):
            c["why"] = "refused: too close in that direction"; return json.dumps(s.summary(c))
        s.done.clear()
        with s.lock: s.cmd = c
        s.done.wait(25.0)
        return s.result or json.dumps(dict(err="timeout"))


def serve(n):
    sk = socket.socket(socket.AF_INET, socket.SOCK_DGRAM); sk.bind(("127.0.0.1", 8112))
    while True:
        data, addr = sk.recvfrom(4096)
        try: out = n.submit(json.loads(data))
        except Exception as e: out = json.dumps(dict(err=str(e)))
        sk.sendto(out.encode(), addr)


def main():
    rclpy.init(); n = Pilot()
    threading.Thread(target=serve, args=(n,), daemon=True).start()
    try: rclpy.spin(n)
    finally:
        for _ in range(10): n.pcmd.publish(Twist()); b = Bool(); b.data = False; n.pses.publish(b); time.sleep(0.05)
        n.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
