#!/usr/bin/env python3
"""Map-frame pose track from a mapping bag (map->odom * odom->base_link from /tf) plus /cmd_vel.
usage: track.py BAG OUT_JSON"""
import sys, json, math
import numpy as np
sys.path.insert(0, '/opt/fleet/tools/slam_drift')
from common import reader, st, qyaw
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
bag, out = sys.argv[1], sys.argv[2]
r, types = reader(bag); ob, mo, cmd = [], [], []
while r.has_next():
    t, data, tr = r.read_next()
    if t not in ('/tf', '/cmd_vel'): continue
    m = deserialize_message(data, get_message(types[t]))
    if t == '/cmd_vel': cmd.append((tr * 1e-9, m.linear.x, m.angular.z)); continue
    for x in m.transforms:
        q = x.transform.translation
        if x.child_frame_id == 'base_link': ob.append((st(x.header), q.x, q.y, qyaw(x.transform.rotation)))
        elif x.child_frame_id == 'odom': mo.append((st(x.header), q.x, q.y, qyaw(x.transform.rotation)))
ob = np.array(sorted(ob)); mo = np.array(sorted(mo))
T = np.arange(ob[0, 0], ob[-1, 0], 0.2)
oyaw = np.unwrap(ob[:, 3]); myaw = np.unwrap(mo[:, 3])
ox, oy, oth = np.interp(T, ob[:, 0], ob[:, 1]), np.interp(T, ob[:, 0], ob[:, 2]), np.interp(T, ob[:, 0], oyaw)
mx, my, mth = np.interp(T, mo[:, 0], mo[:, 1]), np.interp(T, mo[:, 0], mo[:, 2]), np.interp(T, mo[:, 0], myaw)
X = mx + np.cos(mth) * ox - np.sin(mth) * oy; Y = my + np.sin(mth) * ox + np.cos(mth) * oy; TH = mth + oth
cmd = np.array(cmd)
V = np.interp(T, cmd[:, 0], cmd[:, 1]); W = np.interp(T, cmd[:, 0], cmd[:, 2])
json.dump({'t': T.tolist(), 'x': X.tolist(), 'y': Y.tolist(), 'th': TH.tolist(), 'v': V.tolist(), 'w': W.tolist()}, open(out, 'w'))
print(len(T), 'samples')
