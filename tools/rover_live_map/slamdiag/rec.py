import sys, math, json, rclpy, numpy as np
from rclpy.node import Node
from tf2_msgs.msg import TFMessage
from nav_msgs.msg import OccupancyGrid
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
out = sys.argv[1]
def yaw(q): return math.degrees(math.atan2(2*(q.w*q.z+q.x*q.y), 1-2*(q.y*q.y+q.z*q.z)))
class R(Node):
    def __init__(s):
        super().__init__('rec'); s.mo = []; s.ob = None; s.map = None
        s.create_subscription(TFMessage, '/tf', s.tf, 100)
        s.create_subscription(OccupancyGrid, '/map', s.m, QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE))
        s.create_timer(5.0, s.dump)
    def tf(s, m):
        for x in m.transforms:
            t = x.header.stamp.sec + x.header.stamp.nanosec*1e-9
            if x.child_frame_id == 'base_link': s.ob = (t, yaw(x.transform.rotation))
            if x.child_frame_id == 'odom' and s.ob: s.mo.append((t, yaw(x.transform.rotation), s.ob[1], x.transform.translation.x, x.transform.translation.y))
    def m(s, g): s.map = g
    def dump(s):
        json.dump(s.mo, open(out + '.json', 'w'))
        if s.map:
            g = s.map; a = np.array(g.data, dtype=np.int16).reshape(g.info.height, g.info.width)[::-1]
            img = np.full(a.shape, 205, np.uint8); img[a == 0] = 254; img[a > 50] = 0
            with open(out + '.pgm', 'wb') as f: f.write(b'P5\n%d %d\n255\n' % (a.shape[1], a.shape[0])); f.write(img.tobytes())
rclpy.init(); n = R(); rclpy.spin(n)
