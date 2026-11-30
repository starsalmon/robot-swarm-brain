#!/usr/bin/env python3
"""Dry run of the local explorer: same inputs as rover_behaviour (local mode), prints what it WOULD do. Publishes
nothing (no /cmd_vel, no speech). Usage: python3 rover_explore_dryrun.py [seconds]"""
import json, math, os, sys, time
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import numpy as np
import rclpy, tf2_ros
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data, QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import Odometry, OccupancyGrid
from sensor_msgs.msg import LaserScan, Range
from std_msgs.msg import Float32, String
from rover_local_explore import LocalExplorer

DUR = float(sys.argv[1]) if len(sys.argv) > 1 else 60.0
said = []
L = LocalExplorer(say=lambda t: said.append(t), log=lambda t: None)
L.start()


class D(Node):
    def __init__(s):
        super().__init__("rover_explore_dryrun")
        q = qos_profile_sensor_data
        s.create_subscription(LaserScan, "/rover/scan_sync", s.on_scan, q)
        s.create_subscription(Odometry, "/odometry/filtered", s.on_odom, 10)
        mq = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        s.create_subscription(OccupancyGrid, "/map", lambda m: L.on_map(m.data, m.info.width, m.info.height, m.info.resolution, m.info.origin.position.x, m.info.origin.position.y, time.monotonic(), stamp=(m.header.stamp.sec, m.header.stamp.nanosec)), mq)
        for tp, b in (("left", 90), ("right", -90), ("front_left", 45), ("front_right", -45), ("front", 0)):
            s.create_subscription(Range, f"/rover/tof/{tp}", lambda m, tp=tp, b=b: L.on_range(tp, b, m.range, time.monotonic()), q)
        s.create_subscription(Float32, "/rover/battery/voltage", lambda m: L.on_batt(float(m.data), time.monotonic()), q)
        s.create_subscription(String, "/rover/vision/label", lambda m: L.on_vision(json.loads(m.data), time.monotonic()), 10)
        s.tfb = tf2_ros.Buffer(); s.tfl = tf2_ros.TransformListener(s.tfb, s)
        s.create_timer(0.5, s.on_tf); s.create_timer(2.0, s.report); s.t0 = time.monotonic()

    def on_scan(s, m):
        r = np.asarray(m.ranges, float); a = m.angle_min + np.arange(r.size) * m.angle_increment
        ok = np.isfinite(r) & (r > max(0.12, m.range_min)) & (r < m.range_max)
        L.on_scan_xy(r[ok] * np.cos(a[ok]), r[ok] * np.sin(a[ok]), time.monotonic())

    def on_odom(s, m):
        q = m.pose.pose.orientation
        L.on_fodom(m.pose.pose.position.x, m.pose.pose.position.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), time.monotonic())

    def on_tf(s):
        try:
            t = s.tfb.lookup_transform("map", "odom", rclpy.time.Time()).transform
            q = t.rotation
            L.on_map_tf(t.translation.x, t.translation.y, math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)), time.monotonic())
        except Exception:
            pass

    def report(s):
        now = time.monotonic()
        if not L.scan_ok(now):
            print(time.strftime("%H:%M:%S"), "no fresh lidar", flush=True); return
        acts = L.decide(now)
        pl = L.plan if now - L.t_plan < 4 else None
        p = L.mpose(now)
        print(json.dumps(dict(t=time.strftime("%H:%M:%S"), pose=None if p is None else [round(p[0], 2), round(p[1], 2), round(math.degrees(p[2]))],
                              map_tf=now - L.t_m2o < 5, sec=L.sectors(), ahead=round(L.corridor(1), 2), behind=round(L.corridor(-1), 2),
                              charging=L.charging(now), batt=L.batt[-1][1] if L.batt else None,
                              plan=None if pl is None else {k: (round(v, 2) if isinstance(v, float) else v) for k, v in pl.items() if k in ("bearing", "path_m", "size", "n_clusters", "err", "reach_m2", "goal")},
                              would=[a["why"] for a in acts], vision=None if L.vision is None or now - L.t_vision > 8 else L.vision.get("caption"))), flush=True)
        if now - s.t0 > DUR: raise SystemExit


rclpy.init(); n = D()
try: rclpy.spin(n)
except SystemExit: pass
finally: L.stop(); n.destroy_node(); rclpy.try_shutdown()
