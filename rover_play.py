#!/usr/bin/env python3
"""Rover 'play' supervisor (Cain 2026-11-30): keep Rover exploring until PLAY_END, call out when stuck.

Drives nothing itself. rover_behaviour.py (EXPLORE: L8 + VL53 + lidar, bump/stall escapes, wedge stop) does the
driving. This node:
  * presses the software Go (/rover/button) when Go is off and allow_drive is on (never writes /fleet/allow_drive)
  * watches progress: wheel ticks, EKF pose, bump/stall rate, idle holds, WEDGED stops
  * stuck -> speaks via /rover/speech/say (Piper -> AI cam speaker), then recovers: re-press Go if a wedge stopped
    it, otherwise a single /rover/stall pulse so Explorer runs its own reverse + arc escape (rear guard applies).
    While stuck: recovery every ~10 s, a callout every ~30 s.
  * a human Go tap or E-stop (Go drops with allow on and no wedge) pauses play; pressing Go again resumes it.
  * saves an AI cam frame every SNAP_S to SNAP_DIR, writes /logs/rover-play-status.json each second.
  * at PLAY_END (or SIGTERM / docker stop) it turns Go off and says goodbye.
"""
import json, math, os, random, signal, sys, time
from collections import deque
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from std_msgs.msg import Bool, Float32, Int32, String
from nav_msgs.msg import Odometry
from sensor_msgs.msg import CompressedImage

E = lambda k, d: type(d)(os.environ.get(k, d))
PLAY_END = E("PLAY_END", time.time() + 7200.0)
SNAP_S = E("SNAP_S", 60.0)
SNAP_DIR = E("SNAP_DIR", "/captures/play")
STATUS = E("STATUS_FILE", "/logs/rover-play-status.json")
NOTICK_S = E("NOTICK_S", 20.0)       # commanded motion with < NOTICK_MIN ticks for this long = stuck
NOTICK_MIN = E("NOTICK_MIN", 8)
IDLE_S = E("IDLE_S", 20.0)           # Go on but behaviour holding v=w=0 this long = stuck
NOWHERE_S = E("NOWHERE_S", 75.0)     # Go on this long and pose never left a 0.25 m circle = stuck (oscillating)
NOWHERE_M = E("NOWHERE_M", 0.25)
BUMPS_N = E("BUMPS_N", 4)            # this many bump/stall events in 60 s = stuck
CALL_S = E("CALL_S", 30.0)
RECOVER_S = E("RECOVER_S", 10.0)
CHAT_S = E("CHAT_S", 1200.0)

FIRST = ["Help, I'm stuck!", "Uh oh, I'm stuck!", "Help! I can't get out!", "Little help here? I'm stuck."]
AGAIN = ["Still stuck, please help!", "Hello? I'm still stuck!", "Help me, I'm stuck!", "Rover needs rescuing!"]
FREE = ["Phew, I'm free!", "Got out! Back to exploring.", "Free again!"]
CHAT = ["Still exploring!", "This is fun!", "Exploring the house!", "Looking for adventure!"]


def log(msg):
    print(time.strftime("%Y-%m-%d %H:%M:%S") + " " + msg, flush=True)


class Play(Node):
    def __init__(s):
        super().__init__("rover_play")
        s.st = {}; s.t_st = -1e9
        s.ticks = [None, None]; s.tick_total = 0; s.tick_hist = deque()
        s.pose = None; s.t_pose = -1e9; s.pose_moved = False; s.pose0 = None; s.dist = 0.0; s.last_xy = None
        s.batt = None; s.bumps = deque(); s.n_bump = 0
        s.img = None; s.t_snap = 0.0; s.n_snap = 0
        s.t_press = -1e9; s.paused = False; s.prev_go = None; s.prev_allow = None; s.t_allow_off = -1e9
        s.stuck = None; s.n_stuck = 0; s.t_call = -1e9; s.t_rec = -1e9; s.n_call = 0; s.n_rec = 0
        s.t_go_on = None; s.win = None; s.t_idle = None; s.t_chat = time.time()
        s.ending = False; s.t0 = time.time()
        s.create_subscription(String, "/rover/behaviour/status", s.on_status, 10)
        s.create_subscription(Int32, "/rover/wheel/left_ticks_signed", lambda m: s.on_tick(0, m.data), qos_profile_sensor_data)
        s.create_subscription(Int32, "/rover/wheel/right_ticks_signed", lambda m: s.on_tick(1, m.data), qos_profile_sensor_data)
        s.create_subscription(Odometry, "/odometry/filtered", s.on_pose, 10)
        s.create_subscription(Float32, "/rover/battery/voltage", lambda m: setattr(s, "batt", m.data), qos_profile_sensor_data)
        s.create_subscription(Bool, "/rover/bump", lambda m: m.data and s.on_bump("bump"), 10)
        s.create_subscription(Bool, "/rover/stall", lambda m: m.data and s.on_bump("stall"), 10)
        s.create_subscription(CompressedImage, "/rover/camera/image_raw/compressed", lambda m: setattr(s, "img", m), qos_profile_sensor_data)
        s.pbtn = s.create_publisher(Bool, "/rover/button", 10)
        s.pstall = s.create_publisher(Bool, "/rover/stall", 10)
        s.psay = s.create_publisher(String, "/rover/speech/say", 10)
        os.makedirs(SNAP_DIR, exist_ok=True)
        s.create_timer(1.0, s.tick)
        log(f"rover_play up, ends {time.strftime('%H:%M:%S', time.localtime(PLAY_END))}, snaps -> {SNAP_DIR}")

    # ---- inputs ----
    def on_status(s, m):
        try: s.st = json.loads(m.data); s.t_st = time.time()
        except Exception: pass

    def on_tick(s, i, n):
        if s.ticks[i] is not None:
            d = abs(n - s.ticks[i])
            if d < 5000: s.tick_total += d; s.tick_hist.append((time.time(), d))
        s.ticks[i] = n

    def on_pose(s, m):
        p = m.pose.pose.position; xy = (p.x, p.y)
        if s.last_xy is not None:
            d = math.hypot(xy[0] - s.last_xy[0], xy[1] - s.last_xy[1])
            if d < 1.0: s.dist += d
            if d > 1e-4: s.pose_moved = True
        s.last_xy = xy; s.pose = xy; s.t_pose = time.time()

    def on_bump(s, kind):
        if getattr(s, "_self_stall", 0) > time.time(): return      # our own recovery pulse
        s.bumps.append(time.time()); s.n_bump += 1; log(f"{kind} event")

    # ---- outputs ----
    def say(s, text):
        m = String(); m.data = text; s.psay.publish(m); log(f"SAY: {text}")

    def press_go(s, why):
        m = Bool(); m.data = True; s.pbtn.publish(m); s.t_press = time.time(); log(f"Go press ({why})")

    def stall_pulse(s):
        s._self_stall = time.time() + 1.0
        m = Bool(); m.data = True; s.pstall.publish(m); log("recovery: stall pulse -> Explorer reverse + arc escape")

    # ---- 1 Hz ----
    def tick(s):
        now = time.time()
        while s.tick_hist and now - s.tick_hist[0][0] > NOTICK_S: s.tick_hist.popleft()
        while s.bumps and now - s.bumps[0] > 60: s.bumps.popleft()
        if s.img is not None and now - s.t_snap >= SNAP_S:
            try:
                fn = os.path.join(SNAP_DIR, time.strftime("%H%M%S") + ".jpg")
                with open(fn, "wb") as f: f.write(bytes(s.img.data))
                s.n_snap += 1; s.t_snap = now
            except Exception as e:
                log(f"snap failed: {e}"); s.t_snap = now
        if s.ending: return
        if now >= PLAY_END:
            s.finish("time up"); return
        st = s.st; fresh = now - s.t_st < 3.0
        go = bool(st.get("go")) if fresh else None; allow = bool(st.get("allow")) if fresh else None
        why = str(st.get("why", "")); v = float(st.get("v", 0) or 0); w = float(st.get("w", 0) or 0)
        if allow is False and s.prev_allow: s.t_allow_off = now
        if not fresh:
            if now - s.t_st > 10 and int(now) % 30 == 0: log("no /rover/behaviour/status: rover-behaviour down?")
        elif go is False:
            wedged = "WEDGED" in why.upper()
            if s.prev_go and not wedged and allow and now - s.t_allow_off > 10 and now - s.t_press > 4:
                s.paused = True; log("Go turned off by a human (button/E-stop): play PAUSED, press Go to resume")
            if wedged:
                s.mark_stuck(now, "wedged: " + why)
            if not allow:
                if int(now) % 30 == 0: log("allow_drive is OFF (HA): waiting, not touching it")
            elif not s.paused and now - s.t_press > 4:
                s.press_go("wedge recovery" if wedged else "start/resume")
        elif go:
            if s.paused: s.paused = False; log("Go back on: play resumed")
            if s.prev_go is not True: s.t_go_on = now; s.win = (now, s.pose); s.t_idle = None
            s.check_progress(now, v, w, why)
        s.prev_go = go if go is not None else s.prev_go; s.prev_allow = allow if allow is not None else s.prev_allow
        if s.stuck is not None:
            s.stuck_actions(now, go)
        elif go and now - s.t_chat > CHAT_S:
            s.t_chat = now; s.say(f"{random.choice(CHAT)} {s.dist:.0f} metres so far.")
        s.write_status(now, go, allow, why)

    def check_progress(s, now, v, w, why):
        moving = abs(v) > 0.02 or abs(w) > 0.05
        recent = sum(d for _, d in s.tick_hist)
        if moving: s.t_idle = None
        elif s.t_idle is None: s.t_idle = now
        reason = None
        if moving and now - s.t_go_on > NOTICK_S and recent < NOTICK_MIN and len(s.tick_hist) >= 0:
            # tick_hist only holds ticks; need commanded motion over the whole window
            if not hasattr(s, "t_move0") or s.t_move0 is None: s.t_move0 = now
            if now - s.t_move0 > NOTICK_S: reason = f"wheels not turning for {NOTICK_S:.0f} s while commanded"
        else:
            s.t_move0 = None
        if s.t_idle is not None and now - s.t_idle > IDLE_S:
            reason = reason or f"holding still {now - s.t_idle:.0f} s ({why[:80]})"
        if len(s.bumps) >= BUMPS_N:
            reason = reason or f"{len(s.bumps)} bumps/stalls in 60 s"
        if s.pose_moved and s.pose is not None and s.win is not None and s.win[1] is not None:
            t0, p0 = s.win
            if math.hypot(s.pose[0] - p0[0], s.pose[1] - p0[1]) > NOWHERE_M:
                s.win = (now, s.pose)
                if s.stuck is not None: s.unstick(now)
            elif now - t0 > NOWHERE_S:
                reason = reason or f"going nowhere: stayed within {NOWHERE_M} m for {NOWHERE_S:.0f} s"
        elif s.win is not None and s.win[1] is None and s.pose is not None:
            s.win = (now, s.pose)
        if reason: s.mark_stuck(now, reason)
        elif s.stuck is not None and recent > 4 * NOTICK_MIN and moving and not s.pose_moved:
            s.unstick(now)

    def mark_stuck(s, now, reason):
        if s.stuck is None:
            s.stuck = dict(t=now, reason=reason, pose=s.pose); s.n_stuck += 1
            log(f"STUCK #{s.n_stuck}: {reason}")

    def unstick(s, now):
        dur = now - s.stuck["t"]
        log(f"FREE after {dur:.0f} s ({s.n_rec} recoveries so far)")
        if s.n_call and s.t_call >= s.stuck["t"]: s.say(random.choice(FREE))
        s.stuck = None; s.t_idle = None; s.bumps.clear(); s.win = (now, s.pose); s.t_move0 = None

    def stuck_actions(s, now, go):
        first = s.t_call < s.stuck["t"]
        if now - s.t_call >= CALL_S or first:
            s.t_call = now; s.n_call += 1
            s.say(random.choice(FIRST if first else AGAIN))
        if now - s.t_rec >= RECOVER_S and now - s.t_call >= 2.5:
            s.t_rec = now; s.n_rec += 1
            if go: s.stall_pulse()
            else: log("recovery: Go is off, re-pressing handled in main loop")
            s.t_idle = None; s.t_move0 = None
        if now - s.stuck["t"] > 120 and int(now) % 30 == 0:
            log(f"stuck for {now - s.stuck['t']:.0f} s, still calling out and retrying")

    def write_status(s, now, go, allow, why):
        try:
            d = dict(t=time.strftime("%Y-%m-%d %H:%M:%S"), running=not s.ending, ends=time.strftime("%H:%M:%S", time.localtime(PLAY_END)),
                     go=go, allow=allow, paused=s.paused, why=why[:160], odom_dist_m=round(s.dist, 2), ticks=s.tick_total,
                     stuck_now=None if s.stuck is None else s.stuck["reason"], stuck_count=s.n_stuck, callouts=s.n_call,
                     recoveries=s.n_rec, bumps=s.n_bump, battery_v=None if s.batt is None else round(s.batt, 2), snaps=s.n_snap)
            tmp = STATUS + ".tmp"
            with open(tmp, "w") as f: json.dump(d, f)
            os.replace(tmp, STATUS)
        except Exception as e:
            log(f"status write failed: {e}")

    def finish(s, why):
        if s.ending: return
        s.ending = True
        log(f"FINISH ({why}): turning Go off")
        for _ in range(3):
            if s.st.get("go"):
                s.press_go("stop at end"); 
            t = time.time()
            while time.time() - t < 2.5: rclpy.spin_once(s, timeout_sec=0.1)
            if not s.st.get("go"): break
        s.say(f"Play time is over. I drove {s.dist:.0f} metres. That was fun!")
        t = time.time()
        while time.time() - t < 1.0: rclpy.spin_once(s, timeout_sec=0.1)
        s.write_status(time.time(), s.st.get("go"), s.st.get("allow"), "finished: " + why)
        log(f"done: go={s.st.get('go')} dist={s.dist:.1f} m stuck={s.n_stuck} callouts={s.n_call}")


def main():
    rclpy.init()
    n = Play()
    stop = {"f": False}
    signal.signal(signal.SIGTERM, lambda *a: stop.update(f=True))
    signal.signal(signal.SIGINT, lambda *a: stop.update(f=True))
    t = time.time()
    while time.time() - t < 4: rclpy.spin_once(n, timeout_sec=0.1)
    n.say("Play time! Let's explore.")
    try:
        while not stop["f"] and not n.ending:
            rclpy.spin_once(n, timeout_sec=0.1)
    finally:
        n.finish("signal" if stop["f"] else "time up")
        n.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
