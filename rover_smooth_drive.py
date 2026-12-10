#!/usr/bin/env python3
"""Rover smooth drive (2026-12-07): continuous closed-loop driving for live mapping, like a PS4 stick.

20 Hz /cmd_vel + /rover/session. Steering = follow-the-gap over body-wide lidar corridors, biased toward a goal
(map-frame waypoints or a heading) read from GOAL_FILE, so the assistant steers live while it keeps rolling.
Speed eases up/down (accel/decel limits) and scales with clearance; arcs stay gentle (firmware mix caps the
differential, and we slew angular.z). Obstacle checks never skip: corridor < STOP_M or L8 centre < L8_STOP_M or
bump/stall => stop; a lidar gap > COAST_S coasts slowly, > STALE_S stops.
Drive switch: follows /fleet/allow_drive (read only, never writes it). Off or no message for ALLOW_STALE_S => this node sends one
stop (zero cmd_vel + session false) and then nothing, so the HA bridge is the only /cmd_vel source while the switch is off.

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
from nav_msgs.msg import Odometry
from tf2_ros import Buffer, TransformListener
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), "tools", "rover_live_map"))
import keepout
from wp_follow import WP_TOL, carrot, TurnGate, swing_blocked
import escape as ESC

E = lambda k, d: type(d)(os.environ.get(k, d))
GOAL_FILE = E("GOAL_FILE", "/logs/smooth/goal.json")
STATUS_FILE = E("STATUS_FILE", "/logs/smooth/status.json")
CRUISE = E("CRUISE", 0.25)          # cruise command (0..1 of the usable band; 0.25 ≈ 66% actual PWM)
V_MIN = E("V_MIN", 0.06)            # slowest rolling speed near obstacles
STOP_M = E("STOP_M", 0.20)          # corridor clearance from the nose => stop
SLOW_M = E("SLOW_M", 0.80)          # start slowing below this clearance
L8_STOP_M = E("L8_STOP_M", 0.15)
L8_STALE_S = E("L8_STALE_S", 0.8)   # no /rover/tof/l8_cols for this long = L8 down: no motion (check never skipped)
ACC = E("ACC", 0.12)                # m/s^2 ease-in
DEC = E("DEC", 0.35)                # m/s^2 ease-out (safety stop is immediate)
W_MAX = E("W_MAX", 0.06)            # firmware differential cap while rolling
W_SLEW = E("W_SLEW", 0.12)          # per second
SPIN_MIN = E("SPIN_MIN", 0.18)        # in-place spin floor (fraction of the usable band): both wheels must turn (firmware clamps to the same range)
SPIN_W = E("SPIN_W", 0.20)          # in-place spin cruise power
SPIN_EASE_DEG = E("SPIN_EASE_DEG", 45.0)   # goal turns taper from SPIN_W to SPIN_MIN over this many degrees before the turn ends
HEAD_OK_DEG = E("HEAD_OK_DEG", 8.0)    # full cruise only below this heading error to the carrot; slower up to SLOW_TURN_DEG
SPIN_V_OK = E("SPIN_V_OK", 0.03)    # a spin only starts once the roll has eased below this (the firmware mixes an arc, not a spin, while rolling)
IMU_GAP_S = E("IMU_GAP_S", 0.5)         # no IMU sample this long => pause (imu_ok is only 1 Hz / 2 s)
IMU_RESUME_S = E("IMU_RESUME_S", 1.0)   # resume this long after /rover/odom/imu_ok comes back
SPIN_MAX_RATE = E("SPIN_MAX_RATE", 1.0)   # rad/s gyro; above this the spin power eases back toward SPIN_MIN (never pauses)
SPIN_W_MAX = E("SPIN_W_MAX", 0.30); SPIN_W_STEP = E("SPIN_W_STEP", 0.03)   # raise spin power per burst while the gyro sees no turn
SPIN_MIN_RAD = E("SPIN_MIN_RAD", 0.05); SPIN_ESCAPE_S = E("SPIN_ESCAPE_S", 10.0)    # < this per burst = not turning; wedged this long => back out
SPIN_COAST_K = E("SPIN_COAST_K", 0.42)   # s: coast after the cut = K * gyro rate + A * gyro acceleration while still speeding up (fitted on run d + floor tests)
SPIN_COAST_A = E("SPIN_COAST_A", 0.065)  # s^2
SPIN_STILL_GZ = E("SPIN_STILL_GZ", 0.15)  # rad/s: gyro must be below this before a goal spin starts
SPIN_STILL_S = E("SPIN_STILL_S", 0.10)    # s: ... and stay there this long
SPIN_HOLD_S = E("SPIN_HOLD_S", 1.2)     # s: after any spin ends, command nothing (v = w = 0) while the wheels coast to a stop
ALLOW_STALE_S = E("ALLOW_STALE_S", 3.0)   # no /fleet/allow_drive message this long = switch off (same as rover_behaviour)
SPIN_TOL_DEG = E("SPIN_TOL_DEG", 10.0)  # goal turn: stop when the predicted landing is within this of the target heading
SPIN_POWER_S = E("SPIN_POWER_S", 1.0)   # spins are one continuous turn; each SPIN_POWER_S with < SPIN_MIN_RAD turned => more power
COAST_S = E("COAST_S", 0.35); STALE_S = E("STALE_S", 1.0)
NOSE = 0.12; HALF_W = 0.17; SELF_M = 0.12
# Path following (wp_follow.py): pure pursuit on the pruned path, carrot LOOKAHEAD_M ahead of the closest point, since
# rolling arcs are wide (~1.2 m radius at W_MAX 0.015). Turn in place only when the carrot is behind (> TURN_ON_DEG),
# as one continuous turn, until it is within TURN_OFF_DEG; another needs > TURN_AGAIN_DEG for TURN_HOLD_S.
# A goal turn needs SWEEP_R clear all round (body corners ~0.21 m from the lidar), else it keeps rolling; a dead-end
# turn without that room backs out first (rear corridor checked). Any turn stops and backs out when something inside
# SWEEP_R gets closer while turning (a corner swinging into it), and never raises power into a contact. Steering toward a carrot > SLOW_TURN_DEG off rolls at V_MIN.
LOOKAHEAD_M = E("LOOKAHEAD_M", 0.9); TURN_ON_DEG = E("TURN_ON_DEG", 135.0); TURN_OFF_DEG = E("TURN_OFF_DEG", 25.0)
TURN_AGAIN_DEG = E("TURN_AGAIN_DEG", 160.0); TURN_HOLD_S = E("TURN_HOLD_S", 4.0); SWEEP_R = E("SWEEP_R", 0.20)
SLOW_TURN_DEG = E("SLOW_TURN_DEG", 60.0)
# Waypoints come from a path planned through mapped free space, so on a path the goal bias outweighs a wider gap
# elsewhere (0.55/rad let open floor 40 deg off beat a doorway on the path); clearance checks below are unchanged.
BIAS_WPS = E("BIAS_WPS", 1.2)
# Link loss mid-run (drive-board Wi-Fi out of range => IMU stream stops): after RETREAT_AFTER_S, back toward the
# last spot where the link was good (breadcrumbs laid while IMU was healthy), up to RETREAT_M away, slowly, with the
# lidar/keep-out obstacle checks still on, for at most RETREAT_MAX_S. Needs a fresh scan + SLAM pose (ProS3 link).
RETREAT_AFTER_S = E("RETREAT_AFTER_S", 4.0); RETREAT_M = E("RETREAT_M", 1.5); RETREAT_MAX_S = E("RETREAT_MAX_S", 25.0)
# Pinned escape (escape.py): when blocked with no room to turn (a return < SWEEP_R, e.g. a wall 0.16 m beside the front corner) and
# the straight corridors say "blocked" both ways, pick a slow roll (back/forward, straight or on a 1.2 m arc, forward only with L8 clear) or an
# in-place turn that the swept footprint says keeps every return at least as far as now (and >= 2 cm if farther), run it at a fixed slow
# speed (no raised power), abort on any approach, bump/stall, stall in rotation or ESC_MAX_S. No such motion, or more than ESC_MAX_PINS
# pins in ESC_WINDOW_S => the goal fails (status fails +1, "goal failed"): stopped until steer.py sends another goal. Pins have their own budget, separate from the turn-blocked/spin-stuck one.
STALL_N = E("STALL_N", 6); STALL_S = E("STALL_S", 45.0); STALL_MOVE_M = E("STALL_MOVE_M", 0.3)   # STALL_N bump/stall events (>= 1 s apart) within STALL_S without Rover moving STALL_MOVE_M: the goal fails
ESC_MAX_PINS = E("ESC_MAX_PINS", 4); ESC_WINDOW_S = E("ESC_WINDOW_S", 90.0); ESC_BACK_V = E("ESC_BACK_V", 0.07); ESC_MAX_S = E("ESC_MAX_S", 8.0); ESC_L8_M = E("ESC_L8_M", 0.30)
KEEPOUT_FILE = E("KEEPOUT_FILE", "")   # no-go zones in the map frame (virtual walls); "" = none


def wrap(a):
    return (a + math.pi) % (2 * math.pi) - math.pi


class Smooth(Node):
    def __init__(s):
        super().__init__("rover_smooth_drive")
        s.scan = None; s.t_scan = -1e9; s.cols = None; s.t_cols = -1e9; s.bump_t = -1e9
        s.v = 0.0; s.w = 0.0; s.d_prev = 0.0; s.goal = {"mode": "stop"}; s.goal_mt = 0
        s.esc = None; s.pin_hist = []; s.fails = 0; s.fail_why = ""; s.fail_mt = None; s.fail_tip = None; s.spin = None; s.spin_t = -1e9; s.turn_id = None; s.sp_near = 9.0; s.blocked_since = None; s.why = ""; s.odo = 0.0; s.last_xy = None; s.events = []
        q = qos_profile_sensor_data
        s.create_subscription(LaserScan, "/rover/scan", s.on_scan, q)
        s.create_subscription(Float32MultiArray, "/rover/tof/l8_cols", s.on_cols, q)
        s.create_subscription(Bool, "/rover/bump", lambda m: m.data and s.ev("bump"), 10)
        s.create_subscription(Bool, "/rover/stall", lambda m: m.data and s.ev("stall"), 10)
        s.imu_ok = True; s.imu_ok_t = time.monotonic()   # last time imu_ok went true
        s.crumbs = []; s.paused_t = None; s.rt_tgt = None   # last-good-link breadcrumbs (see RETREAT_*)
        s.create_subscription(Bool, "/rover/odom/imu_ok", s.on_imu_ok, 10)
        s.t_imu = time.monotonic(); s.gz = 0.0; s.imu_yaw = None   # yaw from the IMU orientation (fresh, no SLAM lag)
        s.create_subscription(Imu, "/rover/imu/stamped", s.on_imu, qos_profile_sensor_data)
        s.batt = None
        s.create_subscription(Float32, "/rover/battery/voltage", lambda m: setattr(s, "batt", m.data), q)
        s.wheel_v = None; s.t_wheel = -1e9
        s.create_subscription(Odometry, "/rover/odom/wheel", s.on_wheel, qos_profile_sensor_data)
        s.still_since = time.monotonic() - 10.0   # assume stopped at startup; cleared as soon as gyro or wheels move
        s.allow = False; s.t_allow = -1e9; s.was_allowed = False; s.turn_hold_until = -1e9; s.esc_turn_end = False
        s.create_subscription(Bool, "/fleet/allow_drive", s.on_allow, 10)
        s.pcmd = s.create_publisher(Twist, "/cmd_vel", 10)
        s.pses = s.create_publisher(Bool, "/rover/session", 10)
        s.tfb = Buffer(); TransformListener(s.tfb, s)
        s.ko = keepout.Grid(keepout.load(KEEPOUT_FILE))
        s.gate = TurnGate(TURN_ON_DEG, TURN_OFF_DEG, TURN_AGAIN_DEG, TURN_HOLD_S)
        if s.ko.m is not None: s.get_logger().info(f"keep-out: {len(s.ko.polys)} zone(s) from {KEEPOUT_FILE}")
        os.makedirs(os.path.dirname(STATUS_FILE), exist_ok=True)
        s.create_timer(0.05, s.step); s.create_timer(0.25, s.status)
        s.get_logger().info("rover_smooth_drive up")

    def on_imu(s, m):
        s.t_imu = time.monotonic()
        g_prev = s.gz; s.gz = m.angular_velocity.z
        dtg = s.t_imu - getattr(s, "gz_t", s.t_imu)
        if 0.005 < dtg < 0.2:
            a = (s.gz - g_prev) / dtg
            s.gz_acc = 0.6 * getattr(s, "gz_acc", 0.0) + 0.4 * a   # rad/s^2, lightly smoothed
        s.gz_t = s.t_imu
        q = m.orientation
        if q.w != 0.0 or q.z != 0.0: s.imu_yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))

    def on_imu_ok(s, m):
        if m.data and not s.imu_ok: s.imu_ok_t = time.monotonic()
        if not m.data and s.imu_ok: s.ev("imu lost")
        s.imu_ok = m.data
    def on_allow(s, m):
        s.allow = bool(m.data); s.t_allow = time.monotonic()
    def on_wheel(s, m):
        s.wheel_v = m.twist.twist.linear.x; s.t_wheel = time.monotonic()
    def on_scan(s, m): s.scan = m; s.t_scan = time.monotonic()
    def on_cols(s, m): s.cols = list(m.data); s.t_cols = time.monotonic(); s.l8_stale_ev = False
    def note(s, k): s.events = (s.events + [time.strftime("%H:%M:%S ") + k])[-10:]   # status event only: ev() also starts the bump recovery
    def ev(s, k):
        if k in ("bump", "stall"):
            pz = getattr(s, "pose_last", None); h = getattr(s, "hit_hist", []); tn = time.monotonic()
            if not h or tn - h[-1][0] >= 1.0: s.hit_hist = (h + [(tn, pz[0] if pz else 0.0, pz[1] if pz else 0.0)])[-12:]
        s.bump_t = time.monotonic(); s.events = (s.events + [time.strftime("%H:%M:%S ") + k])[-10:]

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
            c, _ = carrot(g.get("wps") or [], p[0], p[1], LOOKAHEAD_M)
            if c is None: return None
            return wrap(math.atan2(c[1] - p[1], c[0] - p[0]) - p[2])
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
        if not (s.allow and now - s.t_allow <= ALLOW_STALE_S):   # HA drive switch off (or its bridge gone): stopped, nothing sent but one stop
            if s.was_allowed:
                s.was_allowed = False; s.note("drive switch off: stopped")
                s.pcmd.publish(Twist()); b = Bool(); b.data = False; s.pses.publish(b)
            s.v = 0.0; s.w = 0.0; s.spin = None; s.esc = None; s.turn_id = None; s.blocked_since = None; s.gate.cancel(now)
            s.why = "stop: drive switch off"; s.pose_last = p
            return
        s.was_allowed = True; spin0 = s.spin
        wheel_fresh = s.wheel_v is not None and now - s.t_wheel < 0.5
        speed = abs(s.wheel_v) if wheel_fresh else abs(s.v)   # measured wheel speed when fresh, else the commanded roll
        if abs(s.gz) < SPIN_STILL_GZ and speed <= SPIN_V_OK:
            if s.still_since is None: s.still_since = now
        else:
            s.still_since = None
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
        elif now < s.turn_hold_until: why = "spin hold"   # a spin just ended: command nothing while the wheels coast to a stop
        elif s.stall_budget(now): why = s.fail_goal("stalled repeatedly")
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
            if now - s.bump_t > 2.0 and s.spin is None and min((math.hypot(x, y) for x, y in s.pts()), default=9.0) >= SWEEP_R:   # spin only with room (run f: spun into a corner at 0.17 m, 3 times)
                pts = s.pts()
                left = max(s.ray(math.radians(a), pts) for a in (45, 60, 75, 90))
                right = max(s.ray(math.radians(-a), pts) for a in (45, 60, 75, 90))
                s.spin = 1.0 if left >= right else -1.0; s.spin_t = now
        elif age > STALE_S: why = f"lidar stale {age:.1f}s"
        elif mode == "wps" and not s.goal.get("wps"): why = "wps done"
        elif mode in ("wps", "heading") and (p is None or getattr(s, "pose_age", 0.0) > 2.0): why = "stop: no map pose (slam?)"
        elif s.failed_hold(): why = "stop: goal failed"   # waiting for steer to give another goal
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
            near = min((math.hypot(x, y) for x, y in pts), default=9.0); room = near >= SWEEP_R
            if s.esc is not None and now - s.esc["last"] > 0.5: s.esc = None   # a bump/stall/stale step interrupted it: re-plan from scratch
            goal_turn = 0 if s.esc is not None else s.gate.update(want, room, now) if (mode in ("wps", "heading") and s.spin is None and not s.blocked_since) or getattr(s, "turn_id", None) == s.spin_t else 0
            if goal_turn and s.spin is None:      # carrot behind: one continuous in-place turn, direction fixed for the turn
                s.spin = goal_turn; s.spin_t = now; s.turn_id = now; s.note("turn %+.0f deg" % math.degrees(want))
            elif mode == "heading" and s.spin is None and want is not None and room and abs(want) > math.radians(TURN_ON_DEG):
                # heading goal past the in-place threshold: do not roll forward first (floor test 1 rolled ~15 deg before the spin)
                s.spin = 1.0 if want >= 0 else -1.0; s.spin_t = now; s.turn_id = now; s.gate.dir = s.spin
                s.note("turn %+.0f deg" % math.degrees(want))
            if s.esc is not None: tv, tw, why = s.escape_step(now, pts, l8)
            elif s.spin is not None:                 # in-place turn (carrot behind, or a dead end): continuous, gyro-rate capped
                if getattr(s, "sp_id", None) != s.spin_t:   # new turn: reset gyro bookkeeping
                    s.sp_id = s.spin_t; s.sp_w = SPIN_W; s.sp_rot = 0.0; s.sp_win = 0.0; s.sp_wt = now; s.sp_near = near
                    s.sp_yaw0 = s.imu_yaw; s.sp_turned = 0.0; s.sp_prev_yaw = s.imu_yaw
                    s.sp_armed = False; s.sp_still_t = None; s.sp_target = None
                if s.imu_yaw is not None and getattr(s, "sp_prev_yaw", None) is not None:
                    s.sp_turned += wrap(s.imu_yaw - s.sp_prev_yaw) * (1.0 if s.spin > 0 else -1.0)   # progress along the turn direction, from IMU yaw
                s.sp_prev_yaw = s.imu_yaw
                rot = abs(s.gz) * dt; s.sp_rot += rot; s.sp_win += rot
                if abs(s.v) > SPIN_V_OK: s.sp_wt = now; s.sp_win = 0.0   # still settling from a roll: not a stalled spin
                if now - s.sp_wt >= SPIN_POWER_S:  # no rotation on the gyro => more power (carpet), never into a contact
                    if s.sp_win < SPIN_MIN_RAD and room: s.sp_w = min(SPIN_W_MAX, s.sp_w + SPIN_W_STEP)
                    s.sp_wt = now; s.sp_win = 0.0
                if abs(s.gz) > SPIN_MAX_RATE: s.sp_w = max(SPIN_MIN, s.sp_w - SPIN_W_STEP * dt * 4)   # slippery floor: ease back, never pause
                mag = s.sp_w
                if getattr(s, "turn_id", None) == s.spin_t and want is not None:   # goal turn: ease out toward the target heading
                    mag = SPIN_MIN + (s.sp_w - SPIN_MIN) * max(0.0, min(1.0, (abs(math.degrees(want)) - TURN_OFF_DEG) / SPIN_EASE_DEG))
                tw = math.copysign(max(SPIN_MIN, mag), s.spin); why = "spin"
                if abs(s.v) > SPIN_V_OK: tw = 0.0; why = "spin settle"   # roll eases to a stop first, then the spin starts as one motion
                if (getattr(s, "turn_id", None) == s.spin_t) and why != "spin settle" and not getattr(s, "sp_armed", False):
                    # still_since is maintained every step from gyro + wheel speed, so a Rover that was already stopped starts at once
                    if s.still_since is None or now - s.still_since < SPIN_STILL_S:
                        tw = 0.0; why = "spin settle"   # wait until Rover is stopped (low gyro, low speed) before the spin starts
                if why == "spin" and (getattr(s, "turn_id", None) == s.spin_t) and not getattr(s, "sp_armed", False):
                    s.sp_armed = True   # spin really starts now: capture the heading change still wanted and the IMU yaw
                    s.sp_turned = 0.0; s.sp_prev_yaw = s.imu_yaw
                    s.sp_target = abs(want) if want is not None else None
                is_goal = getattr(s, "turn_id", None) == s.spin_t
                if near >= SWEEP_R: s.sp_near = min(s.sp_near, near)
                if swing_blocked(near, s.sp_near, SWEEP_R):                       # stop turning before a corner catches it (run c wedged on a door jamb)
                    s.spin = None; s.gate.cancel(now); s.escapes = [e for e in getattr(s, "escapes", []) if now - e < 120] + [now]
                    if len(s.escapes) > 2: why = s.fail_goal("turn blocked repeatedly")
                    else: s.bump_t = now - 0.6; s.ev("turn blocked (%.2f m): backing out" % near); why = "backoff"
                elif is_goal and s.sp_target is not None and s.imu_yaw is not None and why == "spin":
                    # Predicted landing = turned so far + coast (momentum + latency) at the current gyro rate.
                    landing = s.sp_turned + s.coast_rad(now, s.spin)
                    if landing >= s.sp_target - math.radians(SPIN_TOL_DEG) or s.sp_turned >= s.sp_target:
                        s.spin = None; s.gate.cancel(now)   # cut now; the spin-exit hold below keeps the wheels quiet while they coast to a stop
                        s.note("turn cut: turned %.0f predicted %.0f target %.0f deg" % (math.degrees(s.sp_turned), math.degrees(landing), math.degrees(s.sp_target)))
                elif is_goal:
                    if not s.gate.turning(): s.spin = None
                    elif now - s.spin_t > 15: s.spin = None; s.gate.cancel(now)
                else:   # blocked / no-gap / bump-recovery spin: ends when the heading it will coast to is open (not the heading it has now)
                    sg = 1.0 if s.spin > 0 else -1.0; rate = max(0.0, s.gz * sg)
                    if ray(wrap(sg * min(math.pi, SPIN_COAST_K * rate))) > 0.6 or (now - s.spin_t) > 15: s.spin = None
                if s.spin is not None and now - s.spin_t > SPIN_ESCAPE_S and s.sp_rot < 0.35:   # wedged even at full power: back out
                    s.spin = None; s.gate.cancel(now); s.escapes = [e for e in getattr(s, "escapes", []) if now - e < 120] + [now]
                    if len(s.escapes) > 2: why = s.fail_goal("spin stuck repeatedly")
                    else: s.bump_t = now - 0.6; s.ev("spin stuck: backing out"); why = "backoff"
            elif ahead < STOP_M or (l8 is not None and l8 < L8_STOP_M):
                why = f"stop: ahead {ahead:.2f}" + (f" l8 {l8:.2f}" if l8 else "")
                s.v = 0.0
                if s.blocked_since is None: s.blocked_since = now
                if now - s.blocked_since > 1.5:
                    left = max(ray(math.radians(a)) for a in (45, 60, 75, 90))
                    right = max(ray(math.radians(-a)) for a in (45, 60, 75, 90))
                    s.blocked_since = None
                    if room: s.spin = 1.0 if left >= right else -1.0; s.spin_t = now
                    else: why = s.pinned(now, pts, l8)
            elif cl < 0.30 and ahead < 0.45:
                why = "no gap"; s.blocked_since = s.blocked_since or now
                if now - s.blocked_since > 1.5:
                    s.blocked_since = None
                    if room: s.spin = 1.0 if d >= 0 else -1.0; s.spin_t = now
                    else: why = s.pinned(now, pts, l8)
            else:
                s.blocked_since = None
                clear = min(ahead, cl)
                f = max(0.0, min(1.0, (clear - STOP_M) / (SLOW_M - STOP_M)))
                tv = V_MIN + (cruise - V_MIN) * f
                tv *= 1.0 - 0.3 * min(1.0, abs(d) / math.radians(60))
                if want is not None and abs(want) > math.radians(SLOW_TURN_DEG): tv = V_MIN   # sharp corner: tightest arc at the slowest roll
                if want is not None: tv = min(tv, V_MIN + (cruise - V_MIN) * max(0.0, min(1.0, (SLOW_TURN_DEG - abs(math.degrees(want))) / max(1.0, SLOW_TURN_DEG - HEAD_OK_DEG))))   # roll off a turn slowly until the heading error is small (door jambs)
                tw = max(-W_MAX, min(W_MAX, W_MAX * d / math.radians(40)))
                if mode == "raw": tw = float(s.goal.get("w", 0.0))   # calibration: fixed arc, obstacle checks still on
                if age > COAST_S: tv = min(tv, V_MIN); why = "coast"
                s.d_prev = d
        # ease
        if why.startswith("stop") or why in ("bump/stall", "spin hold") or why.startswith("lidar stale"): s.v = 0.0
        elif why in ("backoff", "retreat", "escape roll"): s.v = tv
        elif tv > s.v: s.v = min(tv, s.v + ACC * dt)
        else: s.v = max(tv, s.v - DEC * dt)
        if s.spin is not None and why in ("spin", "spin settle"): s.w = tw
        elif why in ("escape roll", "escape turn"): s.w = tw   # fixed slow command, no slew
        elif why == "backoff": s.w = 0.0   # back out straight
        elif abs(s.w) > W_MAX + 1e-9 and abs(tw) <= W_MAX: s.w = tw   # a rotation command (spin, escape turn) ends at zero, it is never faded out: the drive board spins in place for any |w| >= 0.06 at v < 0.04
        else: s.w += max(-W_SLEW * dt, min(W_SLEW * dt, tw - s.w))
        if why == "spin settle": s.v = 0.0   # waiting for Rover to stop before the spin: command no forward motion
        esc_turn_ended = getattr(s, "esc_turn_end", False); s.esc_turn_end = False
        if (spin0 is not None and s.spin is None and why != "backoff") or esc_turn_ended:   # a spin ended, however: no leftover angular command, no roll until the coast is over
            s.turn_hold_until = now + SPIN_HOLD_S; s.v = 0.0; s.w = 0.0
        active = mode != "stop" and (abs(s.v) > 0.005 or abs(s.w) > 0.005)
        m = Twist(); m.linear.x = s.v if active else 0.0; m.angular.z = s.w if active else 0.0
        if not active: s.w = 0.0
        s.pcmd.publish(m); b = Bool(); b.data = mode != "stop"; s.pses.publish(b); s.why = why; s.pose_last = p   # session steady for the whole run: the drive board beeps on every session edge

    def fail_goal(s, why_s):
        """Repeated turn-blocked / no safe escape: this goal failed, not the run. Stop (safe), forget the escape state and budgets,
        count it in status `fails` for steer.py (blacklists the goal and its area, plans another); held stopped until a different
        goal is written. Every obstacle check stays in force when the next goal starts."""
        now = time.monotonic(); g = s.goal; w = g.get("wps") or []
        s.fails += 1; s.fail_why = why_s; s.fail_mt = s.goal_mt; s.fail_tip = tuple(w[-1]) if g.get("mode") == "wps" and w else None
        s.esc = None; s.spin = None; s.turn_id = None; s.gate.cancel(now); s.escapes = []; s.pin_hist = []; s.blocked_since = None
        s.note("goal failed: %s" % why_s); return "stop: goal failed"

    def stall_budget(s, now):
        """STALL_N bump/stall events within STALL_S that never took Rover more than STALL_MOVE_M apart: it keeps pushing into contact (a spin or
        turn the footprint model called clear, but the robot touches): fail the goal rather than grind (run: spin -> stall -> spin ... for minutes)."""
        h = s.hit_hist = [q for q in getattr(s, "hit_hist", []) if now - q[0] < STALL_S]
        if len(h) < STALL_N: return False
        if max(math.hypot(q[1] - h[-1][1], q[2] - h[-1][2]) for q in h) > STALL_MOVE_M: return False
        s.hit_hist = []; return True

    def failed_hold(s):
        """True while the goal file still holds the failed goal (same file version, or a re-sent goal ending within 0.8 m of it)."""
        if s.fail_mt is None: return False
        if s.goal_mt == s.fail_mt: return True
        w = s.goal.get("wps") or []
        if s.goal.get("mode") == "wps" and s.fail_tip is not None and w and math.hypot(w[-1][0] - s.fail_tip[0], w[-1][1] - s.fail_tip[1]) < 0.8: return True
        s.fail_mt = None; s.fail_tip = None; return False

    def pinned(s, now, pts, l8):
        """Blocked with no room to turn: a swept-footprint escape; else the plain straight back-off when the rear corridor is clear; else give up."""
        s.escapes = [e for e in getattr(s, "escapes", []) if now - e < 120]
        plan = ESC.plan_escape(pts, fwd_ok=l8 is not None and l8 >= ESC_L8_M)
        if plan is not None:
            s.pin_hist.append(now)
            if len(s.pin_hist) > ESC_MAX_PINS: return s.fail_goal("pinned, repeated")
            s.esc = dict(plan=plan, t0=now, last=now, done=0.0, floor=ESC.floor_of(pts)); s.gate.cancel(now)
            s.note("pinned: escape %s" % (("roll %s %.2f m %s" % ("fwd" if plan[1] > 0 else "back", plan[3], "straight" if plan[2] == 0 else "arc left" if plan[2] > 0 else "arc right")) if plan[0] == "roll" else "turn %s %.0f deg" % ("left" if plan[1] > 0 else "right", math.degrees(plan[2]))))
            return "escape"
        if s.ray(0.0, pts, -1) > STOP_M: s.bump_t = now - 0.6; s.ev("no room to turn: backing out"); return "backoff"   # no swept plan: the plain straight back-off (rear corridor checked), as before
        return s.fail_goal("pinned, no clear escape")

    def coast_rad(s, now, sign):
        """Turn still to come in direction sign (+1 left) if the wheels were released now: the turn since the last IMU sample + the coast
        (SPIN_COAST_K x gyro rate + SPIN_COAST_A x gyro acceleration while still speeding up; no acceleration from a stale IMU)."""
        sg = 1.0 if sign > 0 else -1.0; rate = max(0.0, s.gz * sg)
        acc = getattr(s, "gz_acc", 0.0) * sg if now - getattr(s, "gz_t", -1e9) < 0.1 else 0.0
        return rate * min(now - s.t_imu, IMU_GAP_S) + SPIN_COAST_K * rate + SPIN_COAST_A * max(0.0, acc)

    def escape_step(s, now, pts, l8):
        """One 20 Hz step of the chosen escape; returns (tv, tw, why). Ends (stops) on completion or any approach/stall."""
        e = s.esc; e["last"] = now; p = e["plan"]; el = now - e["t0"]; dt = 0.05
        def end(m): s.esc = None; s.esc_turn_end = p[0] == "turn"; s.note("escape ended: " + m); return 0.0, 0.0, "stop: escape " + m
        if el > ESC_MAX_S: return end("timeout")
        if p[0] == "turn":
            e["done"] += abs(s.gz) * dt
            if e["done"] + s.coast_rad(now, p[1]) >= p[2]: return end("turned")   # the turn it will have made once the wheels have coasted to a stop
            if el > 2.0 and e["done"] < 0.05: return end("not turning")              # never raise power into a contact
            if ESC.turn_clear(pts, p[1], 8.0, e["floor"]) < math.radians(6): return end("blocked")
            return 0.0, math.copysign(max(SPIN_MIN, SPIN_W), p[1]), "escape turn"
        _, sign, kap, length = p
        e["done"] += abs(s.v) * dt
        if e["done"] >= length: return end("rolled")
        if sign > 0 and (l8 is None or l8 < ESC_L8_M): return end("l8 close")
        pz = s.pose()
        if s.ko.m is not None and pz is not None and not s.ko.hit(pz[0], pz[1]) and s.ko.ray(pz[0], pz[1], pz[2] + (0.0 if sign > 0 else math.pi), HALF_W, NOSE) <= 0.06: return end("keep-out")
        if ESC.roll_clear(pts, sign, kap, 0.06, e["floor"]) < 0.04: return end("blocked")
        tv = sign * (ESC_BACK_V if sign < 0 else V_MIN)
        return tv, kap * tv, "escape roll"

    def status(s):
        p = getattr(s, "pose_last", None)
        st = dict(t=time.strftime("%H:%M:%S"), v=round(s.v, 3), w=round(s.w, 3), why=s.why, odo=round(s.odo, 2),
                  pose=None if p is None else [round(p[0], 2), round(p[1], 2), round(math.degrees(p[2]))],
                  fails=s.fails, fail_why=s.fail_why, mode=s.goal.get("mode"), wps_left=len(s.goal.get("wps") or []), batt=s.batt, ev=s.events[-3:],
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
