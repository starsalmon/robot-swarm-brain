#!/usr/bin/env python3
"""Offline drift diagnostics for a Rover smooth-run bag (no ROS graph needed).
usage: bagstats.py BAG OUT_JSON
Reports scan rate/gaps, scan stamp latency/jitter, yaw sources (wheel / IMU / EKF / SLAM), map->odom corrections,
rotation rate during scans (skew), and scan-to-scan ICP vs IMU yaw and wheel distance (scale checks)."""
import sys, json, math, bisect
import numpy as np, rosbag2_py
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
bag, out = sys.argv[1], sys.argv[2]
r = rosbag2_py.SequentialReader(); r.open(rosbag2_py.StorageOptions(uri=bag, storage_id='sqlite3'), rosbag2_py.ConverterOptions('', ''))
types = {t.name: t.type for t in r.get_all_topics_and_types()}
def st(h): return h.stamp.sec + h.stamp.nanosec * 1e-9
def qyaw(q): return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
S = {'scan': [], 'sync': [], 'wheel': [], 'imu': [], 'ob': [], 'mo': [], 'static': []}
scans = []   # (stamp_sync, recv, ranges np, angle_min, inc)
meta = {}
want = {'/rover/scan', '/rover/scan_sync', '/rover/odom/wheel', '/rover/imu/stamped', '/tf', '/tf_static'}
while r.has_next():
    t, data, tr = r.read_next()
    if t not in want: continue
    rt = tr * 1e-9; m = deserialize_message(data, get_message(types[t]))
    if t == '/rover/scan':
        S['scan'].append((st(m.header), rt))
        if not meta: meta = dict(frame=m.header.frame_id, n=len(m.ranges), amin=m.angle_min, amax=m.angle_max, inc=m.angle_increment,
                                 scan_time=m.scan_time, time_inc=m.time_increment, rmin=m.range_min, rmax=m.range_max)
    elif t == '/rover/scan_sync':
        S['sync'].append((st(m.header), rt))
        scans.append((st(m.header), rt, np.array(m.ranges, np.float32), m.angle_min, m.angle_increment))
    elif t == '/rover/odom/wheel':
        S['wheel'].append((st(m.header), rt, m.twist.twist.linear.x, m.twist.twist.angular.z, m.pose.pose.position.x, m.pose.pose.position.y, qyaw(m.pose.pose.orientation)))
    elif t == '/rover/imu/stamped':
        S['imu'].append((st(m.header), rt, qyaw(m.orientation), m.angular_velocity.z))
    elif t == '/tf':
        for x in m.transforms:
            tt = x.transform.translation; v = (st(x.header), rt, tt.x, tt.y, qyaw(x.transform.rotation))
            if x.child_frame_id == 'base_link' and x.header.frame_id == 'odom': S['ob'].append(v)
            elif x.child_frame_id == 'odom' and x.header.frame_id == 'map': S['mo'].append(v)
    elif t == '/tf_static':
        for x in m.transforms:
            tt = x.transform.translation; S['static'].append((x.header.frame_id, x.child_frame_id, tt.x, tt.y, tt.z, math.degrees(qyaw(x.transform.rotation))))
A = {k: np.array(v) if k != 'static' else v for k, v in S.items()}
res = {'bag': bag, 'scan_meta': meta, 'static_tf': S['static']}
t0 = A['sync'][0, 1]
# ---- scan rate / gaps
for k in ('scan', 'sync'):
    rv = A[k][:, 1]; d = np.diff(rv); dur = rv[-1] - rv[0]
    res[k + '_rate_hz'] = round(len(rv) / dur, 2); res[k + '_gaps_over_0.25s'] = int((d > 0.25).sum()); res[k + '_gaps_over_1s'] = int((d > 1).sum())
    res[k + '_max_gap_s'] = round(float(d.max()), 2)
# ---- board stamp vs arrival (raw /rover/scan header is the ProS3 clock)
b = A['scan'][:, 0]; rv = A['scan'][:, 1]; off = rv - b; off -= np.median(off)
res['scan_arrival_minus_board_jitter_ms'] = {'p50': round(float(np.percentile(off, 50) * 1e3), 1), 'p90': round(float(np.percentile(off, 90) * 1e3), 1),
                                             'p99': round(float(np.percentile(off, 99) * 1e3), 1), 'min': round(float(off.min() * 1e3), 1)}
db = np.diff(b); res['board_scan_period_ms'] = {'median': round(float(np.median(db) * 1e3), 1), 'std': round(float(db.std() * 1e3), 1)}
sy = A['sync']; res['sync_stamp_minus_arrival_ms'] = {'p50': round(float(np.median(sy[:, 0] - sy[:, 1]) * 1e3), 1), 'p10': round(float(np.percentile(sy[:, 0] - sy[:, 1], 10) * 1e3), 1), 'p90': round(float(np.percentile(sy[:, 0] - sy[:, 1], 90) * 1e3), 1)}
im = A['imu']; ioff = im[:, 1] - im[:, 0]
res['imu_arrival_minus_stamp_ms'] = {'p50': round(float(np.median(ioff) * 1e3), 1), 'p90': round(float(np.percentile(ioff, 90) * 1e3), 1), 'p99': round(float(np.percentile(ioff, 99) * 1e3), 1)}
res['imu_rate_hz'] = round(len(im) / (im[-1, 1] - im[0, 1]), 1); res['imu_gaps_over_0.25s'] = int((np.diff(im[:, 1]) > 0.25).sum())
wh = A['wheel']; res['wheel_rate_hz'] = round(len(wh) / (wh[-1, 1] - wh[0, 1]), 1)
# ---- yaw sources: total turned
def unwrap(a): return np.unwrap(a)
iy = unwrap(im[:, 2]); res['imu_yaw_total_abs_deg'] = round(float(np.abs(np.diff(iy)).sum() * 180 / math.pi), 0)
wy = unwrap(wh[:, 6]); res['wheel_yaw_total_abs_deg'] = round(float(np.abs(np.diff(wy)).sum() * 180 / math.pi), 0)
# wheel yaw rate integrated vs IMU yaw over windows while turning
ob = A['ob']; mo = A['mo']
# ---- map->odom corrections
if len(mo):
    mx, my, myaw = mo[:, 2], mo[:, 3], unwrap(mo[:, 4]); mt = mo[:, 1] - t0
    jumps = []
    for i in range(1, len(mo)):
        dxy = math.hypot(mx[i] - mx[i - 1], my[i] - my[i - 1]); dyaw = abs(myaw[i] - myaw[i - 1]) * 180 / math.pi
        if dxy > 0.05 or dyaw > 1.0: jumps.append((round(float(mt[i]), 1), round(dxy, 3), round(dyaw, 2)))
    res['map_odom_jumps(t,dxy,dyaw)'] = jumps[:80]; res['map_odom_n_jumps'] = len(jumps)
    res['map_odom_final'] = [round(float(mx[-1] - mx[0]), 3), round(float(my[-1] - my[0]), 3), round(float((myaw[-1] - myaw[0]) * 180 / math.pi), 2)]
    # series every 30 s
    ser = []
    for T in np.arange(0, mt[-1], 30):
        j = min(np.searchsorted(mt, T), len(mt) - 1); ser.append((int(T), round(float(mx[j]), 3), round(float(my[j]), 3), round(float(myaw[j] * 180 / math.pi), 2)))
    res['map_odom_series_30s'] = ser
# ---- rotation during scans (skew)
wz = np.abs(im[:, 3]); stime = meta.get('scan_time') or 0.1
if stime <= 0: stime = 0.1
res['scan_time_s_used'] = stime
skew = wz * stime * 180 / math.pi
res['imu_wz_abs_degps'] = {'p50': round(float(np.percentile(wz, 50) * 57.3), 1), 'p90': round(float(np.percentile(wz, 90) * 57.3), 1), 'p99': round(float(np.percentile(wz, 99) * 57.3), 1), 'max': round(float(wz.max() * 57.3), 1)}
res['scan_skew_deg_per_scan'] = {'p50': round(float(np.percentile(skew, 50)), 2), 'p90': round(float(np.percentile(skew, 90)), 2), 'p99': round(float(np.percentile(skew, 99)), 2)}
res['frac_time_turning_over_20degps'] = round(float((wz > 20 / 57.3).mean()), 3)
# ---- scan-to-scan ICP vs IMU yaw and wheel distance
def pts(sc):
    _, _, rg, a0, inc = sc; a = a0 + inc * np.arange(len(rg)); ok = np.isfinite(rg) & (rg > 0.15) & (rg < 8)
    p = np.c_[rg[ok] * np.cos(a[ok]), rg[ok] * np.sin(a[ok])]; return p[::2]
def icp(P, Q, it=30):
    th, tx, ty = 0.0, 0.0, 0.0
    for k in range(it):
        c, s = math.cos(th), math.sin(th); Pt = P @ np.array([[c, s], [-s, c]]) + [tx, ty]
        d = ((Pt[:, None, :] - Q[None, :, :]) ** 2).sum(-1); j = d.argmin(1); dd = np.sqrt(d[np.arange(len(Pt)), j])
        m = dd < (0.3 if k < 15 else 0.1)
        if m.sum() < 30: return None
        A_, B_ = Pt[m], Q[j[m]]; ac, bc = A_.mean(0), B_.mean(0); H = (A_ - ac).T @ (B_ - bc)
        dth = math.atan2(H[0, 1] - H[1, 0], H[0, 0] + H[1, 1]); c2, s2 = math.cos(dth), math.sin(dth); R = np.array([[c2, -s2], [s2, c2]])
        t = bc - R @ ac; th += dth; nt = R @ np.array([tx, ty]) + t; tx, ty = nt
    return th, tx, ty, float(np.median(dd[m])), float(m.mean())
def interp(arr, col, tq, tcol=0):
    return np.interp(tq, arr[:, tcol], arr[:, col])
iyu = np.c_[im[:, 0], iy]
whyaw = np.c_[wh[:, 0], wy]
# wheel distance: integrate |vx| dt on wheel stamps
wd = np.r_[0, np.cumsum(np.abs(wh[1:, 2]) * np.diff(wh[:, 0]).clip(0, 0.5))]
obyaw = unwrap(ob[:, 4]) if len(ob) else None
pairs = []
rng = np.random.default_rng(0)
idx = list(range(0, len(scans) - 6, 3))
for i in idx:
    a, b2 = scans[i], scans[i + 5]
    dt = b2[0] - a[0]
    if dt > 0.8 or dt < 0.3: continue
    dyi = interp(iyu, 1, b2[0]) - interp(iyu, 1, a[0])
    dyw = interp(whyaw, 1, b2[0]) - interp(whyaw, 1, a[0])
    dd = np.interp(b2[0], wh[:, 0], wd) - np.interp(a[0], wh[:, 0], wd)
    P, Q = pts(b2), pts(a)
    if len(P) < 60 or len(Q) < 60: continue
    rr = icp(P, Q)
    if rr is None or rr[3] > 0.05 or rr[4] < 0.6: continue
    pairs.append((a[1] - t0, dyi, dyw, rr[0], math.hypot(rr[1], rr[2]), dd, rr[3]))
P_ = np.array(pairs); res['icp_pairs'] = len(P_)
if len(P_):
    turn = np.abs(P_[:, 3]) > math.radians(8)
    if turn.sum() > 5:
        res['turn_yaw_ratio_imu_over_icp'] = round(float(np.median(P_[turn, 1] / P_[turn, 3])), 3)
        res['turn_yaw_ratio_wheel_over_icp'] = round(float(np.median(P_[turn, 2] / P_[turn, 3])), 3)
        res['turn_yaw_err_imu_minus_icp_deg'] = {'p50': round(float(np.median(np.degrees(P_[turn, 1] - P_[turn, 3]))), 2), 'p90abs': round(float(np.percentile(np.abs(np.degrees(P_[turn, 1] - P_[turn, 3])), 90)), 2)}
        res['n_turn_pairs'] = int(turn.sum())
    st_ = (np.abs(P_[:, 3]) < math.radians(2)) & (P_[:, 4] > 0.04)
    if st_.sum() > 5:
        res['straight_dist_ratio_wheel_over_icp'] = round(float(np.median(P_[st_, 5] / P_[st_, 4])), 3); res['n_straight_pairs'] = int(st_.sum())
        res['straight_yaw_drift_imu_minus_icp_degps'] = round(float(np.median(np.degrees(P_[st_, 1] - P_[st_, 3]))), 3)
    np.save(out.replace('.json', '_pairs.npy'), P_)
json.dump(res, open(out, 'w'), indent=1, default=float)
print(json.dumps({k: v for k, v in res.items() if k not in ('map_odom_jumps(t,dxy,dyaw)', 'map_odom_series_30s')}, indent=1, default=float))
