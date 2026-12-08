#!/usr/bin/env python3
"""Build a replay bag from a smooth-run bag for offline slam_toolbox A/B tests.
usage: prep_replay.py SRC_BAG DST_BAG [ODOM_SHIFT_S] [ODOM_MODE]
ODOM_MODE ekf (default): the live EKF odom->base_link.
ODOM_MODE imu: odom rebuilt from the board-integrated gyro yaw (/rover/imu/stamped) alone, position from wheel
               speed (/rover/odom/wheel vx) along that yaw; wheel yaw rate is not used at all.
Writes:
  /tf            odom->base_link only (the live run's map->odom is dropped), stamps moved by -ODOM_SHIFT_S
  /scan_live     /rover/scan_sync exactly as the live SLAM saw it
  /scan_mid      same ranges, stamped at the middle of the revolution (end stamp - scan_time/2)
  /scan_deskew   motion-compensated with maps/lidar/scan_deskew.py (what rover_scan_stamp now does live)
Message receive times are kept, so ros2 bag play reproduces the live timing."""
import sys, math, bisect
import numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message, serialize_message
from rosidl_runtime_py.utilities import get_message
from common import st, qyaw
sys.path.insert(0, '/opt/fleet/maps/lidar')
from scan_deskew import deskew   # the same code rover_scan_stamp runs live
src, dst = sys.argv[1], sys.argv[2]; SHIFT = float(sys.argv[3]) if len(sys.argv) > 3 else 0.0
MODE = sys.argv[4] if len(sys.argv) > 4 else 'ekf'
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=src, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
TF, LS = get_message('tf2_msgs/msg/TFMessage'), get_message('sensor_msgs/msg/LaserScan')
# pass 1: odom trajectory
ob, iy, wv = [], [], []
IMU, OD = get_message('sensor_msgs/msg/Imu'), get_message('nav_msgs/msg/Odometry')
while r.has_next():
    t, data, tr = r.read_next()
    if t == '/rover/imu/stamped':
        m = deserialize_message(data, IMU); iy.append((st(m.header) - SHIFT, qyaw(m.orientation))); continue
    if t == '/rover/odom/wheel':
        m = deserialize_message(data, OD); wv.append((st(m.header) - SHIFT, m.twist.twist.linear.x)); continue
    if t != '/tf': continue
    m = deserialize_message(data, TF)
    for x in m.transforms:
        if x.child_frame_id == 'base_link' and x.header.frame_id == 'odom':
            ob.append((st(x.header) - SHIFT, x.transform.translation.x, x.transform.translation.y, qyaw(x.transform.rotation)))
ob = np.array(sorted(ob)); ob[:, 3] = np.unwrap(ob[:, 3])
if MODE == 'imu':
    iy = np.array(sorted(iy)); iy[:, 1] = np.unwrap(iy[:, 1]); iy[:, 1] += ob[0, 3] - np.interp(ob[0, 0], iy[:, 0], iy[:, 1])
    wv = np.array(sorted(wv)); x = y = 0.0; P = [(wv[0, 0], ob[0, 1], ob[0, 2])]; x, y = ob[0, 1], ob[0, 2]
    for k in range(1, len(wv)):
        dt = min(wv[k, 0] - wv[k - 1, 0], 0.2); th = np.interp(wv[k, 0] - dt / 2, iy[:, 0], iy[:, 1])
        x += wv[k, 1] * dt * math.cos(th); y += wv[k, 1] * dt * math.sin(th); P.append((wv[k, 0], x, y))
    P = np.array(P)
    ob = np.c_[ob[:, 0], np.interp(ob[:, 0], P[:, 0], P[:, 1]), np.interp(ob[:, 0], P[:, 0], P[:, 2]), np.interp(ob[:, 0], iy[:, 0], iy[:, 1])]
def pose(t):
    return np.interp(t, ob[:, 0], ob[:, 1]), np.interp(t, ob[:, 0], ob[:, 2]), np.interp(t, ob[:, 0], ob[:, 3])
w = rosbag2_py.SequentialWriter(); w.open(rosbag2_py.StorageOptions(uri=dst, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
for i, (n, ty) in enumerate((('/tf', 'tf2_msgs/msg/TFMessage'), ('/scan_live', 'sensor_msgs/msg/LaserScan'), ('/scan_mid', 'sensor_msgs/msg/LaserScan'), ('/scan_deskew', 'sensor_msgs/msg/LaserScan'))):
    w.create_topic(rosbag2_py.TopicMetadata(i + 1, n, ty, 'cdr'))
def setst(h, t): h.stamp.sec = int(math.floor(t)); h.stamp.nanosec = int((t - math.floor(t)) * 1e9) % 1000000000
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=src, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
n = 0; moved = []
while r.has_next():
    t, data, tr = r.read_next()
    if t == '/tf':
        m = deserialize_message(data, TF); keep = [x for x in m.transforms if not (x.child_frame_id == 'odom')]
        if not keep: continue
        for x in keep:
            setst(x.header, st(x.header) - SHIFT)
            if MODE != 'ekf' and x.child_frame_id == 'base_link':
                px, py, pth = pose(st(x.header)); x.transform.translation.x, x.transform.translation.y = float(px), float(py)
                x.transform.rotation.x = x.transform.rotation.y = 0.0; x.transform.rotation.z, x.transform.rotation.w = math.sin(pth / 2), math.cos(pth / 2)
        m.transforms = keep; w.write('/tf', serialize_message(m), tr)
    elif t == '/rover/scan_sync':
        m = deserialize_message(data, LS); w.write('/scan_live', data, tr)
        te = st(m.header); T = m.scan_time if 0.05 < m.scan_time < 0.3 else 0.1; tm = te - T / 2
        setst(m.header, tm); w.write('/scan_mid', serialize_message(m), tr)
        if te - T >= ob[0, 0] and te <= ob[-1, 0]:
            rgd, tmd, spread = deskew(m.ranges, m.angle_min, m.angle_increment, m.range_min, m.range_max, te, T, pose)
            m.ranges = rgd; m.intensities = []; setst(m.header, tmd); moved.append(spread)
        w.write('/scan_deskew', serialize_message(m), tr); n += 1
print(f'{n} scans; odom {MODE}; odom shift {SHIFT*1e3:.0f} ms; deskew yaw spread p50 {np.degrees(np.median(moved)):.2f} p99 {np.degrees(np.percentile(moved, 99)):.2f} deg')
