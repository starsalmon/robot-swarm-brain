#!/usr/bin/env python3
"""Rover smooth drive (2026-12-07): continuous closed-loop driving for live mapping, like a PS4 stick.

20 Hz /cmd_vel + /rover/session. Steering = follow-the-gap over body-wide lidar corridors, biased toward a goal
(map-frame waypoints or a heading) read from GOAL_FILE, so the assistant steers live while it keeps rolling.
Speed eases up/down (accel/decel limits) and scales with clearance; arcs stay gentle (firmware mix caps the
differential, and we slew angular.z). Obstacle checks never skip: corridor < STOP_M or L8 centre < L8_STOP_M or
bump/stall => stop; a lidar gap > COAST_S coasts slowly, > STALE_S stops. Never touches /fleet/allow_drive.

GOAL_FILE JSON: {"mode":"wps","wps":[[x,y],...]} | {"mode":"heading","yaw":deg} | {"mode":"gap"} | {"mode":"stop"}
  optional "v" (cruise m/s). Status -> STATUS_FILE at 4 Hz.
"""
import json, math, os, sys, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from geometry_msgs.msg import Twist
from sensor_msgs.msg import Imu, LaserScan
from std_msgs.msg import Bool, Float32, Float32MultiArray
from tf2_ros import Buffer, TransformListener
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "tools", "rover_live_map"))
import keepout
from wp_follow import WP_TOL, next_wp, needs_face

E = lambda k, d: type(d)(os.environ.get(k, d))
GOAL_FILE = E("GOAL_FILE", "/logs/smooth/goal.json")
STATUS_FILE = E("STATUS_FILE", "/logs/smooth/status.json")
CRUISE = E("CRUISE", 0.13)          # m/s
V_MIN = E("V_MIN", 0.06)            # slowest rolling speed near obstacles
STOP_M = E("STOP_M", 0.20)          # corridor clearance from the nose => stop
SLOW_M = E("SLOW_M", 0.80)          # start slowing below this clearance
L8_STOP_M = E("L8_STOP_M", 0.15)
L8_STALE_S = E("L8_STALE_S", 0.8)   # no /rover/tof/l8_cols for this long = L8 down: no motion (check never skipped)
ACC = E("ACC", 0.12)                # m/s^2 ease-in
DEC = E("DEC", 0.35)                # m/s^2 ease-out (safety stop is immediate)
W_MAX = E("W_MAX", 0.06)            # firmware differential cap while rolling
W_SLEW = E("W_SLEW", 0.12)          # per second
SPIN_W = E("SPIN_W", 0.09)          # rare dead-end spin (v=0)
IMU_GAP_S = E("IMU_GAP_S", 0.5)         # no IMU sample this long => pause (imu_ok is only 1 Hz / 2 s)
IMU_RESUME_S = E("IMU_RESUME_S", 1.0)   # resume this long after /rover/odom/imu_ok comes back
SPIN_MAX_RATE = E("SPIN_MAX_RATE", 0.6)   # rad/s gyro; cut a spin burst above this so scan matching keeps up
SPIN_W_MAX = E("SPIN_W_MAX", 0.18); SPIN_W_STEP = E("SPIN_W_STEP", 0.03)   # raise spin power per burst while the gyro sees no turn
SPIN_MIN_RAD = E("SPIN_MIN_RAD", 0.05); SPIN_ESCAPE_S = E("SPIN_ESCAPE_S", 10.0)    # < this per burst = not turning; wedged this long => back out
SPIN_ON_S = E("SPIN_ON_S", 0.35); SPIN_OFF_S = E("SPIN_OFF_S", 0.8)   # dead-end spins: short bursts + scan-match pauses
COAST_S = E("COAST_S", 0.35); STALE_S = E("STALE_S", 1.0)
NOSE = 0.12; HALF_W = 0.17; SELF_M = 0.12
# Rolling arcs are wide (W_MAX caps the differential: ~1.2 m radius at W_MAX 0.015 on the 2026-12-09 runs), so a waypoint
# close by and well off the nose can't be reached by rolling and the rover orbits it. Then it turns in place to face it
# (same short gyro-checked bursts as dead-end spins), and rolls on once it is within FACE_DONE_DEG.
# Waypoints come from a path planned through mapped free space, so on a path the goal bias outweighs a wider gap
# elsewhere (0.55/rad let open floor 40 deg off beat a doorway on the path); clearance checks below are unchanged.
BIAS_WPS = E("BIAS_WPS", 1.2)
TURN_R_M = E("TURN_R_M", 1.2); FACE_DEG = E("FACE_DEG", 60.0); FACE_DONE_DEG = E("FACE_DONE_DEG", 15.0)
# Link loss mid-run (drive-board Wi-Fi out of range => IMU stream stops): after RETREAT_AFTER_S, back toward the
# last spot where the link was good (breadcrumbs laid while IMU was healthy), up to RETREAT_M away, slowly, with the
# lidar/keep-out obstacle checks still on, for at most RETREAT_MAX_S. Needs a fresh scan + SLAM pose (ProS3 link).
RETREAT_AFTER_S = E("RETREAT_AFTER_S", 4.0); RETREAT_M = E("RETREAT_M", 1.5); RETREAT_MAX_S = E("RETREAT_MAX_S", 25.0)
KEEPOUT_FILE = E("KEEPOUT_FILE", "")   # no-go zones in the map frame (virtual walls); "" = none


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Smooth(Node):
    def __init__(s):
        super().__init__("rover_smooth_drive")
        s.scan = None; s.t_scan = -1e9; s.cols = None; s.t_cols = -1e9; s.bump_t = -1e9
        s.v = 0.0; s.w = 0.0; s.d_prev = 0.0; s.goal = {"mode": "stop"}; s.goal_mt = 0
        s.spin = None; s.blocked_since = None; s.why = ""; s.odo = 0.0; s.last_xy = None; s.events = []
        q = qos_profile_sensor_data
        s.create_subscription(LaserScan, "/rover/scan", s.on_scan, q)
        s.create_subscription(Float32MultiArray, "/rover/tof/l8_cols", s.on_cols, q)
        s.create_subscription(Bool, "/rover/bump", lambda m: m.data and s.ev("bump"), 10)
        s.create_subscription(Bool, "/rover/stall", lambda m: m.data and s.ev("stall"), 10)
        s.imu_ok = True; s.imu_ok_t = time.monotonic()   # last time imu_ok went true
        s.crumbs = []; s.paused_t = None; s.rt_tgt = None   # last-good-link breadcrumbs (see RETREAT_*)
        s.create_subscription(Bool, "/rover/odom/imu_ok", s.on_imu_ok, 10)
        s.t_imu = time.monotonic(); s.gz = 0.0
        s.create_subscription(Imu, "/rover/imu/stamped", s.on_imu, qos_profile_sensor_data)
        s.batt = None
        s.create_subscription(Float32, "/rover/battery/voltage", lambda m: setattr(s, "batt", m.data), q)
        s.pcmd = s.create_publisher(Twist, "/cmd_vel", 10)
        s.pses = s.create_publisher(Bool, "/rover/session", 10)
        s.tfb = Buffer(); TransformListener(s.tfb, s)
        s.ko = keepout.Grid(keepout.load(KEEPOUT_FILE))
        if s.ko.m is not None: s.get_logger().info(f"keep-out: {len(s.ko.polys)} zone(s) from {KEEPOUT_FILE}")
        os.makedirs(os.path.dirname(STATUS_FILE), exist_ok=True)
        s.create_timer(0.05, s.step); s.create_timer(0.25, s.status)
        s.get_logger().info("rover_smooth_drive up")

    def on_imu(s, m):
        s.t_imu = time.monotonic(); s.gz = m.angular_velocity.z

    def on_imu_ok(s, m):
        if m.data and not s.imu_ok: s.imu_ok_t = time.monotonic()
        if not m.data and s.imu_ok: s.ev("imu lost")
        s.imu_ok = m.data
    def on_scan(s, m): s.scan = m; s.t_scan = time.monotonic()
    def on_cols(s, m): s.cols = list(m.data); s.t_cols = time.monotonic(); s.l8_stale_ev = False
    def ev(s, k): s.bump_t = time.monotonic(); s.events = (s.events + [time.strftime("%H:%M:%S ") + k])[-10:]

    def pose(s):
        try:
            t = s.tfb.lookup_transform("map", "base_link", rclpy.time.Time())
            q = t.transform.rotation
            st = t.header.stamp.sec + t.header.stamp.nanosec * 1e-9
            s.pose_age = self_now = s.get_clock().now().nanoseconds * 1e-9 - st
            return t.transform.translation.x, t.transform.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
        except Exception:
            return None

    def pts(s):
        m = s.scan; out = []
        if m is None: return out
        for i, r in enumerate(m.ranges):
            if math.isfinite(r) and SELF_M < r < m.range_max:
                a = m.angle_min + i * m.angle_increment
                out.append((r * math.cos(a), r * math.sin(a)))
        return out

    @staticmethod
    def ray(h, pts, sign=1):
        ch, sh = math.cos(-h), math.sin(-h); best = 3.0
        for x, y in pts:
            xr = sign * (x * ch - y * sh); yr = x * sh + y * ch
            if xr > 0 and abs(yr) < HALF_W: best = min(best, xr - NOSE)
        return best

    def l8(s):
        if s.cols is None or time.monotonic() - s.t_cols > 0.6 or len(s.cols) != 8: return None
        v = [c for c in s.cols[2:6] if c > 0.02]
        return min(v) if v else None

    def read_goal(s):
        try:
            mt = os.stat(GOAL_FILE).st_mtime
            if mt != s.goal_mt: s.goal = json.load(open(GOAL_FILE)); s.goal_mt = mt
        except Exception:
            pass

    def want_rel(s, p):
        """Desired direction relative to the nose (rad) or None for 'straight on / best gap'."""
        g = s.goal; mode = g.get("mode")
        if p is None: return None
        if mode == "wps":
            wps = next_wp(g.get("wps") or [], p[0], p[1])
            if not wps: return None
            s.want_d = math.hypot(wps[0][0] - p[0], wps[0][1] - p[1])
            return wrap(math.atan2(wps[0][1] - p[1], wps[0][0] - p[0]) - p[2])
        if mode == "heading": return wrap(math.radians(g["yaw"]) - p[2])
        return None

    def retreat(s, now, p, age):
        """IMU/link lost: wait RETREAT_AFTER_S, then ease back toward the last good-link breadcrumb (obstacle checks on)."""
        lost = now - (s.paused_t or now)
        if s.goal.get("mode", "stop") == "stop" or RETREAT_M <= 0 or lost < RETREAT_AFTER_S: return 0.0, 0.0, "stop: imu paused"
        if p is None or getattr(s, "pose_age", 9.0) > 2.0 or age > STALE_S or not s.crumbs: return 0.0, 0.0, "stop: imu paused (no pose to retreat)"
        if lost > RETREAT_AFTER_S + RETREAT_MAX_S: return 0.0, 0.0, "stop: imu paused (retreat done)"
        if s.rt_tgt is None:   # newest crumb at least RETREAT_M away (else the oldest one we have)
            s.rt_tgt = s.crumbs[0]
            for c in reversed(s.crumbs):
                if math.hypot(c[0] - p[0], c[1] - p[1]) >= RETREAT_M: s.rt_tgt = c; break
            s.ev("link lost: retreating to %.1f,%.1f" % tuple(s.rt_tgt))
        tx, ty = s.rt_tgt
        if math.hypot(tx - p[0], ty - p[1]) < 0.25: return 0.0, 0.0, "stop: imu paused (at last good link)"
        b = wrap(math.atan2(ty - p[1], tx - p[0]) - p[2]); pts = s.pts()
        ko = s.ko.m is not None and not s.ko.hit(p[0], p[1])
        if abs(wrap(b - math.pi)) < math.radians(70):   # target behind: reverse, steering the tail toward it
            e = wrap(b - math.pi)
            back = s.ray(0.0, pts, -1)
            if ko: back = min(back, s.ko.ray(p[0], p[1], p[2] + math.pi, HALF_W, NOSE))
            if back <= STOP_M: return 0.0, 0.0, "stop: retreat blocked behind"
            return -0.07, max(-W_MAX, min(W_MAX, W_MAX * e / math.radians(40))), "retreat"
        ahead = s.ray(b, pts)
        if ko: ahead = min(ahead, s.ko.ray(p[0], p[1], p[2] + b, HALF_W, NOSE))
        l8 = s.l8()
        if ahead <= STOP_M or (l8 is not None and l8 < L8_STOP_M): return 0.0, 0.0, "stop: retreat blocked"
        return V_MIN * max(0.0, math.cos(b)), max(-W_MAX, min(W_MAX, W_MAX * b / math.radians(40))), "retreat"

    def step(s):
        now = time.monotonic(); dt = 0.05; s.read_goal(); p = s.pose()
        if p is not None:
            if s.last_xy is not None:
                d = math.hypot(p[0] - s.last_xy[0], p[1] - s.last_xy[1])
                if d < 0.5: s.odo += d
            s.last_xy = p[:2]
        healthy = now - s.t_imu <= IMU_GAP_S and s.imu_ok and now - s.imu_ok_t >= IMU_RESUME_S
        if healthy:
            s.paused_t = None; s.rt_tgt = None
            if p is not None and getattr(s, "pose_age", 9.0) < 1.0 and (not s.crumbs or math.hypot(p[0] - s.crumbs[-1][0], p[1] - s.crumbs[-1][1]) > 0.3):
                s.crumbs = (s.crumbs + [p[:2]])[-60:]
        elif s.paused_t is None: s.paused_t = now
        mode = s.goal.get("mode", "stop"); cruise = float(s.goal.get("v", CRUISE))
        age = now - s.t_scan; tv = 0.0; tw = 0.0; why = ""
        if mode == "stop": why = "goal stop"
        elif s.cols is None or time.monotonic() - s.t_cols > L8_STALE_S:
            why = "stop: l8 stale"
            if not getattr(s, "l8_stale_ev", False): s.ev("l8 stale"); s.l8_stale_ev = True
        elif mode == "back":   # assistant-requested ease-back (rear corridor checked), e.g. off a curtain
            if s.ray(0.0, s.pts(), -1) > STOP_M and age < STALE_S: why = "backoff"; tv = -0.07
            else: why = "stop: behind"
        elif mode == "spin" and s.spin is None and age < STALE_S:   # assistant-requested slow in-place spin to the open side
            pts = s.pts()
            left = max(s.ray(math.radians(a), pts) for a in (45, 60, 75, 90))
            right = max(s.ray(math.radians(-a), pts) for a in (45, 60, 75, 90))
            s.spin = float(s.goal.get("dir", 1.0 if left >= right else -1.0)); s.spin_t = now; s.goal = {"mode": "gap", "v": CRUISE}
            why = "spin"
        elif now - s.t_imu > IMU_GAP_S or not s.imu_ok or now - s.imu_ok_t < IMU_RESUME_S:
            if now - s.t_imu > IMU_GAP_S: s.imu_ok_t = now
            s.spin = None; tv, tw, why = s.retreat(now, p, age)
        elif now - s.bump_t < 0.6: why = "bump/stall"
        elif now - s.bump_t < 2.2 and s.ray(0.0, s.pts(), -1) > STOP_M:   # recover: ease back ~0.1 m, then spin to open side
            why = "backoff"; tv = -0.07
            if now - s.bump_t > 2.0 and s.spin is None:
                pts = s.pts()
                left = max(s.ray(math.radians(a), pts) for a in (45, 60, 75, 90))
                right = max(s.ray(math.radians(-a), pts) for a in (45, 60, 75, 90))
                s.spin = 1.0 if left >= right else -1.0; s.spin_t = now
        elif age > STALE_S: why = f"lidar stale {age:.1f}s"
        elif mode == "wps" and not s.goal.get("wps"): why = "wps done"
        elif mode in ("wps", "heading") and (p is None or getattr(s, "pose_age", 0.0) > 2.0): why = "stop: no map pose (slam?)"
        else:
            pts = s.pts(); want = s.want_rel(p)
            # keep-out zones are virtual walls (lidar sees straight through glass); skipped if already inside one so it can leave
            ko = s.ko.m is not None and p is not None and not s.ko.hit(p[0], p[1])
            ray = (lambda h: min(s.ray(h, pts), s.ko.ray(p[0], p[1], p[2] + h, HALF_W, NOSE))) if ko else (lambda h: s.ray(h, pts))
            ahead = ray(0.0); l8 = s.l8()
            # follow-the-gap with goal bias + hysteresis
            best = None
            for k in range(-12, 13):
                d = math.radians(5 * k); cl = ray(d)
                bias = 0.0 if want is None else abs(wrap(d - want))
                sc = min(cl, 1.6) - (BIAS_WPS if mode == "wps" else 0.55) * bias - 0.25 * abs(d - s.d_prev) - (0.1 * abs(d) if want is None else 0)
                if cl < 0.30: sc -= 5
                if best is None or sc > best[0]: best = (sc, d, cl)
            _, d, cl = best
            if s.spin is not None:                 # dead-end: spin in short bursts, pausing for scan match, until a gap shows up front
                if getattr(s, "sp_id", None) != s.spin_t:   # new spin: reset gyro bookkeeping
                    s.sp_id = s.spin_t; s.sp_w = SPIN_W; s.sp_rot = 0.0; s.sp_burst = 0.0; s.sp_k = -1
                k = int((now - s.spin_t) // (SPIN_ON_S + SPIN_OFF_S)); ph = (now - s.spin_t) % (SPIN_ON_S + SPIN_OFF_S)
                if k != s.sp_k:                    # burst ended: no rotation on the gyro => more power next burst (carpet)
                    if s.sp_k >= 0 and s.sp_burst < SPIN_MIN_RAD: s.sp_w = min(SPIN_W_MAX, s.sp_w + SPIN_W_STEP)
                    s.sp_k = k; s.sp_burst = 0.0
                rot = abs(s.gz) * dt; s.sp_rot += rot; s.sp_burst += rot
                tw = math.copysign(s.sp_w, s.spin) if ph < SPIN_ON_S else 0.0; why = "spin" if ph < SPIN_ON_S else "spin pause"
                if abs(s.gz) > SPIN_MAX_RATE: tw = 0.0; why = "spin pause"   # slippery floor (tiles): same duty spins ~3x faster
                if getattr(s, "face_id", None) == s.spin_t:   # turning to face the next waypoint: done once it is near the nose
                    if want is None or (abs(want) < math.radians(FACE_DONE_DEG) and ph >= SPIN_ON_S): s.spin = None
                    elif (now - s.spin_t) > 15: s.spin = None
                    else: s.spin = math.copysign(1.0, want)   # never overshoot round the long way
                elif (ahead > 0.6 and ph >= SPIN_ON_S) or (now - s.spin_t) > 15: s.spin = None
                elif now - s.spin_t > SPIN_ESCAPE_S and s.sp_rot < 0.35:   # wedged even at full spin power: back out, then turn
                    s.spin = None; s.escapes = [e for e in getattr(s, "escapes", []) if now - e < 120] + [now]
                    if len(s.escapes) > 2: s.goal = {"mode": "stop"}; s.ev("stuck: gave up"); why = "stop: stuck"
                    else: s.bump_t = now - 0.6; s.ev("spin stuck: backing out"); why = "backoff"
            elif ahead < STOP_M or (l8 is not None and l8 < L8_STOP_M):
                why = f"stop: ahead {ahead:.2f}" + (f" l8 {l8:.2f}" if l8 else "")
                s.v = 0.0
                if s.blocked_since is None: s.blocked_since = now
                if now - s.blocked_since > 1.5:
                    left = max(ray(math.radians(a)) for a in (45, 60, 75, 90))
                    right = max(ray(math.radians(-a)) for a in (45, 60, 75, 90))
                    s.spin = 1.0 if left >= right else -1.0; s.spin_t = now; s.blocked_since = None
            elif cl < 0.30 and ahead < 0.45:
                why = "no gap"; s.blocked_since = s.blocked_since or now
                if now - s.blocked_since > 1.5:
                    s.spin = 1.0 if d >= 0 else -1.0; s.spin_t = now; s.blocked_since = None
            elif mode == "wps" and want is not None and needs_face(want, getattr(s, "want_d", 9.0), TURN_R_M, FACE_DEG):
                s.blocked_since = None; why = "face wp"   # eases to a stop, then turns in gyro-checked bursts
                s.spin = math.copysign(1.0, want); s.spin_t = now; s.face_id = now; s.ev("face wp %.0f deg" % math.degrees(want))
            else:
                s.blocked_since = None
                clear = min(ahead, cl)
                f = max(0.0, min(1.0, (clear - STOP_M) / (SLOW_M - STOP_M)))
                tv = V_MIN + (cruise - V_MIN) * f
                tv *= 1.0 - 0.3 * min(1.0, abs(d) / math.radians(60))
                if want is not None and abs(want) > math.radians(100) and ahead < 0.6: tv = V_MIN
                tw = max(-W_MAX, min(W_MAX, W_MAX * d / math.radians(40)))
                if mode == "raw": tw = float(s.goal.get("w", 0.0))   # calibration: fixed arc, obstacle checks still on
                if age > COAST_S: tv = min(tv, V_MIN); why = "coast"
                s.d_prev = d
        # ease
        if why.startswith("stop") or why in ("bump/stall",) or why.startswith("lidar stale"): s.v = 0.0
        elif why in ("backoff", "retreat"): s.v = tv
        elif tv > s.v: s.v = min(tv, s.v + ACC * dt)
        else: s.v = max(tv, s.v - DEC * dt)
        if s.spin is not None and why in ("spin", "spin pause"): s.w = tw
        else: s.w += max(-W_SLEW * dt, min(W_SLEW * dt, tw - s.w))
        active = mode != "stop" and (abs(s.v) > 0.005 or abs(s.w) > 0.005)
        m = Twist(); m.linear.x = s.v if active else 0.0; m.angular.z = s.w if active else 0.0
        if not active: s.w = 0.0
        s.pcmd.publish(m); b = Bool(); b.data = mode != "stop"; s.pses.publish(b); s.why = why; s.pose_last = p   # session steady for the whole run: the drive board beeps on every session edge

    def status(s):
        p = getattr(s, "pose_last", None)
        st = dict(t=time.strftime("%H:%M:%S"), v=round(s.v, 3), w=round(s.w, 3), why=s.why, odo=round(s.odo, 2),
                  pose=None if p is None else [round(p[0], 2), round(p[1], 2), round(math.degrees(p[2]))],
                  mode=s.goal.get("mode"), wps_left=len(s.goal.get("wps") or []), batt=s.batt, ev=s.events[-3:],
                  scan_age=round(time.monotonic() - s.t_scan, 2), imu_ok=s.imu_ok)
        try:
            json.dump(st, open(STATUS_FILE + ".tmp", "w")); os.replace(STATUS_FILE + ".tmp", STATUS_FILE)
        except Exception:
            pass


def main():
    rclpy.init(); n = Smooth()
    try: rclpy.spin(n)
    finally:
        for _ in range(10): n.pcmd.publish(Twist()); b = Bool(); b.data = False; n.pses.publish(b); time.sleep(0.05)
        n.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
