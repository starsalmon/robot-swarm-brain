#!/usr/bin/env python3
"""IMU dropout forensics: per gap (>1 s) start/duration, board-stamp gap vs arrival gap, yaw turned (board),
EKF yaw change inside the gap, EKF catch-up step after, commanded turn, scan gaps overlapping, drive_diag text.
usage: gapcheck.py BAG OUT_JSON"""
import sys, json, math
import numpy as np
from common import reader, st, qyaw
from rclpy.serialization import deserialize_message
from rosidl_runtime_py.utilities import get_message
bag, out = sys.argv[1], sys.argv[2]
r, types = reader(bag)
raw, imu, ob, cmd, diag, scan, wifi, mo = [], [], [], [], [], [], [], []
while r.has_next():
    t, data, tr = r.read_next(); rt = tr * 1e-9
    if t not in ('/imu/data', '/rover/imu/stamped', '/tf', '/cmd_vel', '/rover/drive_diag', '/rover/scan_sync', '/rover/tof/wifi'): continue
    m = deserialize_message(data, get_message(types[t]))
    if t == '/imu/data': raw.append((st(m.header), rt, qyaw(m.orientation), m.angular_velocity.z))
    elif t == '/rover/imu/stamped': imu.append((rt, qyaw(m.orientation)))
    elif t == '/tf':
        for x in m.transforms:
            if x.child_frame_id == 'base_link': ob.append((st(x.header), qyaw(x.transform.rotation)))
            if x.child_frame_id == 'odom': mo.append((rt, x.transform.translation.x, x.transform.translation.y, qyaw(x.transform.rotation)))
    elif t == '/cmd_vel': cmd.append((rt, m.linear.x, m.angular.z))
    elif t == '/rover/drive_diag': diag.append((rt, m.data))
    elif t == '/rover/scan_sync': scan.append(rt)
    elif t == '/rover/tof/wifi': wifi.append((rt, list(m.data)))
raw = np.array(raw); imu = np.array(imu); ob = np.array(ob); ob = ob[np.argsort(ob[:, 0])]; ob[:, 1] = np.unwrap(ob[:, 1])
cmd = np.array(cmd); scan = np.array(scan); t0 = raw[0, 1]
ry = np.unwrap(raw[:, 2])
ga = np.diff(raw[:, 1]); gb = np.diff(raw[:, 0])
res = {'bag': bag, 'imu_raw_msgs': len(raw), 'board_stamp_gap_over_0.2s': int((gb > 0.2).sum()), 'arrival_gap_over_0.2s': int((ga > 0.2).sum()),
       'board_period_ms_p50': round(float(np.median(gb) * 1000), 1)}
G = []
for i in np.where(ga > 1.0)[0]:
    s, e = raw[i, 1], raw[i + 1, 1]
    y0, y1 = ry[i], ry[i + 1]
    k0, k1 = np.searchsorted(ob[:, 0], s), np.searchsorted(ob[:, 0], e)
    e_in = ob[min(k1, len(ob) - 1), 1] - ob[min(k0, len(ob) - 1), 1] if k1 > k0 else 0.0
    k2 = np.searchsorted(ob[:, 0], e + 0.5)
    e_after = ob[min(k2, len(ob) - 1), 1] - ob[min(k1, len(ob) - 1), 1]
    cm = cmd[(cmd[:, 0] > s) & (cmd[:, 0] < e)]
    sc = scan[(scan > s) & (scan < e)]
    dg = [d for (tt, d) in diag if s - 1 < tt < e + 1]
    G.append({'t_rel_s': round(float(s - t0), 1), 'dur_s': round(float(e - s), 2), 'board_dt_s': round(float(raw[i + 1, 0] - raw[i, 0]), 2),
              'board_yaw_turn_deg': round(math.degrees(y1 - y0), 1), 'ekf_yaw_in_gap_deg': round(math.degrees(e_in), 1),
              'ekf_catchup_0.5s_deg': round(math.degrees(e_after), 1), 'cmd_wz_mean': round(float(cm[:, 2].mean()), 2) if len(cm) else None,
              'cmd_vx_mean': round(float(cm[:, 1].mean()), 3) if len(cm) else None, 'scans_in_gap': int(len(sc)), 'diag': dg[:3]})
res['gaps_over_1s'] = G
# scan gaps overlapping vs not
sg = np.diff(scan); res['scan_gaps_over_0.5s'] = int((sg > 0.5).sum())
ov = 0
for j in np.where(sg > 0.5)[0]:
    if ((raw[:-1, 1][ga > 0.3] < scan[j + 1]) & (raw[1:, 1][ga > 0.3] > scan[j])).any(): ov += 1
res['scan_gaps_overlapping_imu_gaps'] = ov
# map->odom steps
mo = np.array(mo)
if len(mo) > 2:
    dyaw = np.degrees(np.abs(np.angle(np.exp(1j * np.diff(mo[:, 3])))))
    dxy = np.hypot(np.diff(mo[:, 1]), np.diff(mo[:, 2]))
    J = [{'t_rel_s': round(float(mo[k + 1, 0] - t0), 1), 'dyaw_deg': round(float(dyaw[k]), 2), 'dxy_m': round(float(dxy[k]), 3)} for k in np.where((dyaw > 2) | (dxy > 0.15))[0]]
    res['map_odom_jumps'] = J
res['wifi_sample'] = wifi[:2]
json.dump(res, open(out, 'w'), indent=1); print(json.dumps({k: v for k, v in res.items() if k != 'map_odom_jumps'}, indent=1)); print('map_odom_jumps', len(res.get('map_odom_jumps', [])))
