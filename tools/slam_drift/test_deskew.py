#!/usr/bin/env python3
"""Synthetic check of maps/lidar/scan_deskew.py: a 90 deg/s pivot in a 4 m square room.
usage: python3 tools/slam_drift/test_deskew.py   (exit 1 on failure)"""
import math, os, sys
import numpy as np
sys.path.insert(0, os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', '..', 'maps', 'lidar'))
from scan_deskew import deskew, OdomHistory
def room(ang):
    c, s = math.cos(ang), math.sin(ang)
    return min(t for t in ((2 / abs(c)) if abs(c) > 1e-9 else 1e9, (2 / abs(s)) if abs(s) > 1e-9 else 1e9))
N, amin, T, te, w = 500, -math.pi, 0.1, 10.0, math.radians(90); inc = 2 * math.pi / N
h = OdomHistory()
for k in range(31):
    t = te - 1 + k * 0.033; h.add(t, 0.0, 0.0, w * (t - te))      # odom ends ~10 ms before te: extrapolation path
a = amin + inc * np.arange(N); ti = te - T * (1 - np.mod(-a, 2 * math.pi) / (2 * math.pi))
raw = [room(w * (t - te) + aa) for t, aa in zip(ti, a)]; raw[10:40] = [float('nan')] * 30; raw[100] = float('inf')
truth = np.array([room(w * (-T / 2) + aa) for aa in a])
assert h.covers(te - T, te)
out, tm, spread = deskew(raw, amin, inc, 0.05, 12.0, te, T, h.pose); out = np.array(out); f = np.isfinite(out)
e_raw, e_out = np.nanmedian(np.abs(np.array(raw) - truth)), np.median(np.abs(out[f] - truth[f]))
print(f'median range error raw {e_raw*100:.1f} cm, deskewed {e_out*100:.2f} cm, NaN kept {int(np.isnan(out).sum())}, spread {math.degrees(spread):.1f} deg')
ok = e_out < 0.005 < e_raw and abs(tm - (te - T / 2)) < 1e-9 and np.isnan(out).sum() >= 25
sys.exit(0 if ok else 1)
