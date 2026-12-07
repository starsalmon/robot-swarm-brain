#!/usr/bin/env python3
"""Rover map guard (2026-12-07): stop mapping when SLAM heading and the gyro disagree.

Compares the change in map->base_link yaw (slam_toolbox) with the change in the drive board's gap-proof
integrated yaw (/rover/imu/stamped orientation, unwrapped by rover_odom.py) over WINDOW_S. If they differ by
more than LIMIT_DEG, the scan matcher has jumped (or the map has flipped): write the STOP file and goal=stop
for rover_smooth_drive / steer.py, and write TRIP_FILE with the details so the last good autosave is kept.
Never publishes /cmd_vel and never touches /fleet/allow_drive.
"""
import collections, json, math, os, time
import rclpy
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Imu
from tf2_ros import Buffer, TransformListener

E = lambda k, d: type(d)(os.environ.get(k, d))
WINDOW_S = E("WINDOW_S", 4.0); LIMIT_DEG = E("LIMIT_DEG", 25.0)
PERSIST_S = E("PERSIST_S", 1.0)   # a real SLAM jump persists; a gyro burst arriving just ahead of the EKF TF does not
D = E("SMOOTH_DIR", "/logs/smooth")
TRIP_FILE = D + "/GUARD_TRIP"; STOP_FILE = D + "/STOP"; GOAL = D + "/goal.json"; LOG = D + "/guard.log"


def yaw_q(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
def wrap(a): return (a + math.pi) % (2 * math.pi) - math.pi


class Guard(Node):
    def __init__(s):
        super().__init__("rover_map_guard")
        s.imu = None; s.t_imu = -1e9; s.hist = collections.deque(); s.slam_u = None; s.slam_prev = None
        s.bad_t = None; s.worst = 0.0; s.tripped = os.path.exists(TRIP_FILE)
        s.create_subscription(Imu, "/rover/imu/stamped", s.on_imu, qos_profile_sensor_data)
        s.tfb = Buffer(); TransformListener(s.tfb, s)
        s.create_timer(0.2, s.tick); s.create_timer(10.0, s.report)
        s.log(f"guard up: window {WINDOW_S}s limit {LIMIT_DEG} deg (tripped={s.tripped})")

    def log(s, msg):
        line = time.strftime("%H:%M:%S ") + msg; s.get_logger().info(msg)
        with open(LOG, "a") as f: f.write(line + "\n")

    def on_imu(s, m): s.imu = yaw_q(m.orientation); s.t_imu = time.monotonic()

    def tick(s):
        now = time.monotonic()
        try:
            t = s.tfb.lookup_transform("map", "base_link", rclpy.time.Time())
        except Exception:
            return
        age = s.get_clock().now().nanoseconds * 1e-9 - (t.header.stamp.sec + t.header.stamp.nanosec * 1e-9)
        if s.imu is None or now - s.t_imu > 0.5 or age > 1.0:
            s.hist.clear(); return            # no fresh pair: start a new window
        sy = yaw_q(t.transform.rotation)
        s.slam_u = sy if s.slam_u is None else s.slam_u + wrap(sy - s.slam_prev)
        s.slam_prev = sy
        s.hist.append((now, s.slam_u, s.imu_u(s.imu)))
        while s.hist and now - s.hist[0][0] > WINDOW_S: s.hist.popleft()
        if len(s.hist) < 5 or now - s.hist[0][0] < WINDOW_S * 0.8: return
        _, s0, i0 = s.hist[0]; _, s1, i1 = s.hist[-1]
        err = math.degrees((s1 - s0) - (i1 - i0))
        s.worst = max(s.worst, abs(err))
        if abs(err) <= LIMIT_DEG: s.bad_t = None
        elif s.bad_t is None: s.bad_t = now
        if abs(err) > LIMIT_DEG and not s.tripped and now - s.bad_t >= PERSIST_S:
            s.tripped = True
            info = dict(t=time.strftime("%H:%M:%S"), err_deg=round(err, 1), slam_d=round(math.degrees(s1 - s0), 1),
                        imu_d=round(math.degrees(i1 - i0), 1), window_s=WINDOW_S,
                        pose=[round(t.transform.translation.x, 2), round(t.transform.translation.y, 2), round(math.degrees(sy))])
            open(STOP_FILE, "w").close()
            json.dump({"mode": "stop"}, open(GOAL + ".tmp", "w")); os.replace(GOAL + ".tmp", GOAL)
            json.dump(info, open(TRIP_FILE, "w"))
            s.log(f"TRIP: SLAM vs gyro yaw disagree {err:+.1f} deg over {WINDOW_S}s {info} -> STOP, keep last good autosave")

    def imu_u(s, y):
        if not hasattr(s, "_iu"): s._iu, s._ip = y, y
        s._iu += wrap(y - s._ip); s._ip = y
        return s._iu

    def report(s):
        if s.hist: s.log(f"ok: worst |slam-gyro| {s.worst:.1f} deg in last 10 s"); s.worst = 0.0


def main():
    rclpy.init(); n = Guard()
    try: rclpy.spin(n)
    finally: n.destroy_node(); rclpy.shutdown()


if __name__ == "__main__":
    main()
