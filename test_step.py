#!/usr/bin/env python3
"""Drives Smooth.step() with a fake scan/pose/L8/IMU (no robot, nothing published beyond the test's own ROS domain):
run in a container with ROS_DOMAIN_ID=77 so /cmd_vel never reaches Rover.  usage: python3 test_step.py  (from the repo root)"""
import math, os, sys, time
os.environ.setdefault("ROS_DOMAIN_ID", "77"); os.environ["STATUS_FILE"] = "/tmp/test_status.json"; os.environ["GOAL_FILE"] = "/tmp/test_goal.json"
sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import rclpy
from sensor_msgs.msg import LaserScan
import rover_smooth_drive as R
rclpy.init(); n = R.Smooth(); out = []
n.pcmd = type("P", (), {"publish": lambda self, m: out.append((m.linear.x, m.angular.z))})()
n.pses = type("P", (), {"publish": lambda self, m: None})()
def scan(walls):
    m = LaserScan(); m.angle_min = -math.pi; m.angle_increment = math.radians(1); m.range_min = 0.1; m.range_max = 8.0
    m.ranges = [float(walls(math.degrees(m.angle_min) + i)) for i in range(360)]; return m
def setup(pose, wps, walls):
    n.pose = lambda: pose; n.pose_age = 0.0
    n.scan = scan(walls); n.cols = [1.5] * 8
    n.goal = {"mode": "wps", "wps": [list(w) for w in wps], "v": 0.1}; n.goal_mt = 1e18   # read_goal sees no newer file
    n.spin = None; n.blocked_since = None; n.v = 0.0; n.w = 0.0; n.imu_ok = True; n.imu_ok_t = time.monotonic() - 5; n.bump_t = -1e9
def run(sec, pose=None, walls=None):
    out.clear(); t0 = time.monotonic()
    while time.monotonic() - t0 < sec:
        n.t_scan = n.t_cols = n.t_imu = time.monotonic(); n.step(); time.sleep(0.05)
    return list(out)
open_ = lambda a: 4.0
# 1. carrot ahead in open space: rolls, no exception
setup((0, 0, 0.0), [(3, 0)], open_); o = run(1.5); assert o[-1][0] > 0.0, o[-1]; print("open ahead: rolls", o[-1])
# 2. carrot behind in open space: one continuous turn (no zero gaps), no exception
setup((0, 0, 0.0), [(-3, 0.1)], open_); o = run(3.0); tw = [w for v, w in o if abs(v) < 0.01]
assert sum(1 for w in tw if abs(w) > 0.05) > 0.9 * len(tw), "turn has gaps"; assert len({math.copysign(1, w) for w in tw if abs(w) > 0.05}) == 1; print("behind: continuous turn", o[-1], n.events[-1:])
# 3. a wall swings into the body's radius while turning: stops turning and backs out
setup((0, 0, 0.0), [(-3, 0.1)], open_); run(1.0)
n.scan = scan(lambda a: 0.15 if 80 < a < 100 else 4.0); o = run(1.5); print("wall in swing:", o[:2], o[-1], n.events[-2:])
assert any(v < -0.01 for v, w in o) or all(abs(w) < 0.01 for v, w in o), "should back out or stop turning"
# 4. dead end, no room (everything within 0.18 m ahead), rear clear: no exception
setup((0, 0, 0.0), [(3, 0)], lambda a: 0.17 if abs(a) < 60 else 2.0); o = run(3.0); print("dead end:", o[-1], n.events[-2:])
# 5. dead end with room turns
setup((0, 0, 0.0), [(3, 0)], lambda a: 0.19 if abs(a) < 20 else 4.0); o = run(3.0); print("blocked ahead:", o[-1], n.events[-2:])
print("ok")
