"""Shared helpers for the slam_drift tools (bag reading, scan points, 2-D ICP)."""
import math
import numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
def st(h): return h.stamp.sec + h.stamp.nanosec * 1e-9
def qyaw(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
def reader(bag):
    r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
    types = {t.name: t.type for t in r.get_all_topics_and_types()}
    return r, types
def load(bag, scan_topic='/rover/scan_sync'):
    """scans: list of (stamp, recv, ranges, angle_min, inc, scan_time); ob: odom->base_link [stamp, recv, x, y, yaw]; imu: [stamp, recv, yaw, wz]"""
    r, types = reader(bag); scans, ob, imu, wheel, raw = [], [], [], [], []
    while r.has_next():
        t, data, tr = r.read_next(); rt = tr * 1e-9
        if t == scan_topic:
            m = deserialize_message(data, get_message(types[t])); scans.append((st(m.header), rt, np.array(m.ranges, np.float32), m.angle_min, m.angle_increment, m.scan_time))
        elif t == '/rover/scan':
            m = deserialize_message(data, get_message(types[t])); raw.append((st(m.header), rt))
        elif t == '/tf':
            m = deserialize_message(data, get_message(types[t]))
            for x in m.transforms:
                if x.child_frame_id == 'base_link' and x.header.frame_id == 'odom':
                    tt = x.transform.translation; ob.append((st(x.header), rt, tt.x, tt.y, qyaw(x.transform.rotation)))
        elif t == '/rover/imu/stamped':
            m = deserialize_message(data, get_message(types[t])); imu.append((st(m.header), rt, qyaw(m.orientation), m.angular_velocity.z))
        elif t == '/rover/odom/wheel':
            m = deserialize_message(data, get_message(types[t])); wheel.append((st(m.header), rt, m.twist.twist.linear.x, m.twist.twist.angular.z))
    ob = np.array(ob); ob = ob[np.argsort(ob[:, 0])]; ob[:, 4] = np.unwrap(ob[:, 4])
    imu = np.array(imu); imu[:, 2] = np.unwrap(imu[:, 2])
    return scans, ob, imu, np.array(wheel), np.array(raw)
def pts(rg, a0, inc, step=2, rmax=8.0):
    a = a0 + inc * np.arange(len(rg)); ok = np.isfinite(rg) & (rg > 0.15) & (rg < rmax)
    return np.c_[rg[ok] * np.cos(a[ok]), rg[ok] * np.sin(a[ok])][::step]
def icp(P, Q, th0=0.0, it=30):
    """align P onto Q; returns (dyaw, tx, ty, median_resid, inlier_frac) or None"""
    th, tx, ty = th0, 0.0, 0.0
    for k in range(it):
        c, s = math.cos(th), math.sin(th); Pt = P @ np.array([[c, s], [-s, c]]) + [tx, ty]
        d = ((Pt[:, None, :] - Q[None, :, :]) ** 2).sum(-1); j = d.argmin(1); dd = np.sqrt(d[np.arange(len(Pt)), j])
        m = dd < (0.3 if k < 15 else 0.08)
        if m.sum() < 30: return None
        A, B = Pt[m], Q[j[m]]; ac, bc = A.mean(0), B.mean(0); H = (A - ac).T @ (B - bc)
        dth = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1]); c2, s2 = math.cos(dth), math.sin(dth); R = np.array([[c2, -s2], [s2, c2]])
        t = bc - R @ ac; th += dth; nt = R @ np.array([tx, ty]) + t; tx, ty = nt
    return th, tx, ty, float(np.median(dd[m])), float(m.mean())
