import json, math, time, os, rclpy, numpy as np
from rclpy.node import Node
from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
from nav_msgs.msg import OccupancyGrid
from tf2_ros import Buffer, TransformListener
rclpy.init(); n = Node("gb_mpose"); b = Buffer(); TransformListener(b, n)
S = {"t": 0}
def onmap(m):
    if time.time() - S["t"] < 4: return
    S["t"] = time.time()
    a = np.array(m.data, dtype=np.int8).reshape(m.info.height, m.info.width)
    np.save("/tmp/map_tmp.npy", a); os.replace("/tmp/map_tmp.npy", "/tmp/map.npy")
    json.dump({"ox": m.info.origin.position.x, "oy": m.info.origin.position.y, "res": m.info.resolution, "w": m.info.width, "h": m.info.height}, open("/tmp/map_meta.tmp", "w")); os.replace("/tmp/map_meta.tmp", "/tmp/map_meta.json")
q = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
n.create_subscription(OccupancyGrid, "/map", onmap, q)
def tick():
    try:
        t = b.lookup_transform("map", "base_link", rclpy.time.Time())
        qq = t.transform.rotation; y = math.atan2(2*(qq.w*qq.z+qq.x*qq.y), 1-2*(qq.y*qq.y+qq.z*qq.z))
        json.dump({"x": t.transform.translation.x, "y": t.transform.translation.y, "yaw": math.degrees(y), "t": time.time()}, open("/tmp/mpose.tmp", "w"))
        os.replace("/tmp/mpose.tmp", "/tmp/mpose.json")
    except Exception: pass
n.create_timer(0.2, tick); rclpy.spin(n)
