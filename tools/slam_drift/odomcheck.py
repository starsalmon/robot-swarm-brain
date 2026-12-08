#!/usr/bin/env python3
"""Odom yaw health: IMU message gaps, EKF yaw jumps, and odom-vs-ICP turn error with/without IMU gaps.
usage: odomcheck.py BAG OUT_JSON"""
import sys, json, math
import numpy as np
from common import load, pts, icp
bag, out = sys.argv[1], sys.argv[2]
scans, ob, imu, wheel, raw = load(bag)
res = {'bag': bag}
g = np.diff(imu[:, 1]); big = g > 0.2
res['imu_gaps_over_0.2s'] = int(big.sum()); res['imu_gap_total_s'] = round(float(g[big].sum()), 1)
res['imu_gap_p50_p90_max_s'] = [round(float(np.percentile(g[big], q)), 2) for q in (50, 90, 100)] if big.any() else []
dur = imu[-1, 1] - imu[0, 1]; res['imu_gap_time_frac'] = round(float(g[big].sum() / dur), 3)
# yaw turned across gaps (IMU absolute yaw keeps counting on the board)
jy = np.degrees(np.abs(imu[1:, 2] - imu[:-1, 2]))[big]
res['yaw_change_across_gaps_deg_p50_p90_max'] = [round(float(np.percentile(jy, q)), 1) for q in (50, 90, 100)] if big.any() else []
# EKF yaw rate spikes (catch-up jumps)
dt = np.diff(ob[:, 0]); dy = np.diff(ob[:, 4]); ok = dt > 1e-3
rate = np.degrees(np.abs(dy[ok] / dt[ok])); res['ekf_yaw_rate_over_150dps_count'] = int((rate > 150).sum())
res['ekf_yaw_step_max_deg'] = round(float(np.degrees(np.abs(dy).max())), 2)
# wheel odom gaps
wg = np.diff(wheel[:, 1]); res['wheel_gaps_over_0.2s'] = int((wg > 0.2).sum()); res['wheel_gap_total_s'] = round(float(wg[wg > 0.2].sum()), 1)
# scan arrival gaps
sg = np.diff(np.array([s[1] for s in scans])); res['scan_gaps_over_0.3s'] = int((sg > 0.3).sum()); res['scan_gap_total_s'] = round(float(sg[sg > 0.3].sum()), 1)
# turn pairs: error vs gaps
gs = imu[1:, 1][big] - g[big]; ge = imu[1:, 1][big]
E = []
for i in range(0, len(scans) - 6, 2):
    a, b = scans[i], scans[i + 5]
    if not (0.35 < b[0] - a[0] < 0.7): continue
    d_ekf = np.interp(b[0], ob[:, 0], ob[:, 4]) - np.interp(a[0], ob[:, 0], ob[:, 4])
    if abs(d_ekf) < math.radians(6): continue
    P, Q = pts(*b[2:5]), pts(*a[2:5])
    if len(P) < 60 or len(Q) < 60: continue
    r = icp(P, Q, th0=d_ekf)
    if r is None or r[3] > 0.04 or r[4] < 0.6: continue
    hasgap = bool(((ge > a[0] - 0.3) & (gs < b[0])).any())
    wz = abs(d_ekf) / (b[0] - a[0])
    E.append((math.degrees(d_ekf - r[0]), hasgap, math.degrees(wz)))
E = np.array(E)
for lab, m in (('no_gap', E[:, 1] == 0), ('imu_gap', E[:, 1] == 1)):
    if m.sum(): res['turn_err_' + lab] = {'n': int(m.sum()), 'rms_deg': round(float(np.sqrt(np.mean(E[m, 0] ** 2))), 2), 'p90abs': round(float(np.percentile(np.abs(E[m, 0]), 90)), 2)}
for lo, hi in ((0, 30), (30, 60), (60, 200)):
    m = (E[:, 2] >= lo) & (E[:, 2] < hi) & (E[:, 1] == 0)
    if m.sum(): res[f'turn_err_nogap_{lo}-{hi}dps'] = {'n': int(m.sum()), 'rms_deg': round(float(np.sqrt(np.mean(E[m, 0] ** 2))), 2), 'mean_deg': round(float(np.mean(E[m, 0])), 2)}
json.dump(res, open(out, 'w'), indent=1); print(json.dumps(res, indent=1))
