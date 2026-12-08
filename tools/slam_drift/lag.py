#!/usr/bin/env python3
"""Timing check: which time offset tau makes odom (EKF odom->base_link) / IMU yaw best match scan-to-scan ICP yaw?
usage: lag.py BAG OUT_JSON. Scan pairs 0.5 s apart; ICP yaw is the truth; odom yaw sampled at (scan stamp + tau).
tau > 0 means odom is stamped LATER than the scans it should match (odom lags / scans stamped early)."""
import sys, json, math
import numpy as np
from common import load, pts, icp
bag, out = sys.argv[1], sys.argv[2]
scans, ob, imu, wheel, raw = load(bag)
P = []
for i in range(0, len(scans) - 6, 2):
    a, b = scans[i], scans[i + 5]; dt = b[0] - a[0]
    if not (0.35 < dt < 0.7): continue
    dy = np.interp(b[0], ob[:, 0], ob[:, 4]) - np.interp(a[0], ob[:, 0], ob[:, 4])
    if abs(dy) < math.radians(6): continue          # turning pairs only (timing shows up as yaw error)
    Pp, Qq = pts(*b[2:5]), pts(*a[2:5])
    if len(Pp) < 60 or len(Qq) < 60: continue
    r = icp(Pp, Qq, th0=dy)
    if r is None or r[3] > 0.04 or r[4] < 0.6: continue
    P.append((a[0], b[0], r[0], b[5]))
P = np.array(P); res = {'bag': bag, 'n_turn_pairs': len(P)}
taus = np.arange(-0.30, 0.301, 0.01)
for name, arr, col in (('ekf', ob, 4), ('imu', imu, 2)):
    rms = []
    for tau in taus:
        e = (np.interp(P[:, 1] + tau, arr[:, 0], arr[:, col]) - np.interp(P[:, 0] + tau, arr[:, 0], arr[:, col])) - P[:, 2]
        rms.append(float(np.sqrt(np.mean(np.degrees(e) ** 2))))
    k = int(np.argmin(rms)); res[name] = {'best_tau_ms': round(float(taus[k] * 1e3)), 'rms_deg_at_best': round(rms[k], 2), 'rms_deg_at_0': round(rms[30], 2),
                                          'curve': [(round(float(t * 1e3)), round(v, 2)) for t, v in zip(taus[::3], rms[::3])]}
# yaw scale at best tau
tb = res['ekf']['best_tau_ms'] / 1e3
d_odom = np.interp(P[:, 1] + tb, ob[:, 0], ob[:, 4]) - np.interp(P[:, 0] + tb, ob[:, 0], ob[:, 4])
res['ekf_yaw_scale_vs_icp'] = round(float(np.sum(d_odom * P[:, 2]) / np.sum(P[:, 2] ** 2)), 4)
json.dump(res, open(out, 'w'), indent=1); print(json.dumps({k: v for k, v in res.items()}, indent=1))
