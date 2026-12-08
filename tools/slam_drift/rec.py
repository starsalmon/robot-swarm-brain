#!/usr/bin/env python3
"""Record slam_toolbox output during a replay: map->odom (from /tf) and /pose. usage: rec.py OUT_JSON"""
import sys, json, rclpy, math
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from geometry_msgs.msg import PoseWithCovarianceStamped
from common import st, qyaw
class R(Node):
    def __init__(s):
        super().__init__('drift_rec'); s.mo, s.pose = [], []
        s.create_subscription(TFMessage, '/tf', s.tf, 200); s.create_subscription(PoseWithCovarianceStamped, '/pose', s.p, 50)
        s.create_timer(5.0, s.dump)
    def tf(s, m):
        for x in m.transforms:
            if x.child_frame_id == 'odom': s.mo.append((st(x.header), x.transform.translation.x, x.transform.translation.y, qyaw(x.transform.rotation)))
    def p(s, m): s.pose.append((st(m.header), m.pose.pose.position.x, m.pose.pose.position.y, qyaw(m.pose.pose.orientation)))
    def dump(s): json.dump({'mo': s.mo[::5], 'pose': s.pose}, open(sys.argv[1], 'w'))
rclpy.init(); n = R()
try: rclpy.spin(n)
except Exception: pass
finally: n.dump()
