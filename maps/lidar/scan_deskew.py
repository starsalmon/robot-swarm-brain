"""Motion compensation (deskew) for one STL-19P revolution.

The STL-19P spins clockwise seen from above, so in ROS angles (CCW positive, angle = -sensor angle) the
sweep runs from the front through -90 deg (right), the back and +90 deg (left) to the front again; the
revolution closes at the front, at the stamp the Pro S3 puts on it (millis() when the revolution ends).
Without deskew every bin is drawn from the pose at the end of the revolution: in a 90 deg/s pivot the first
bins are 9 deg off, which smears and doubles walls in the map. Here every bin is moved into the base pose at
mid-revolution using odom, and the scan is stamped at mid-revolution.

pose(t) -> (x, y, yaw) in the odom frame for an array of times t (unwrapped yaw).
Returns (ranges, t_mid, yaw_spread_rad). Bins keep the same angle grid; when two points land in one bin
the nearer wins; bins that receive nothing are inf.
"""
import math

import numpy as np


def bin_times(n, angle_min, angle_increment, t_end, scan_time):
    a = angle_min + angle_increment * np.arange(n)
    s = np.mod(-a, 2 * math.pi)                      # sensor angle, clockwise from the front
    return a, t_end - scan_time * (1.0 - s / (2 * math.pi))


def deskew(ranges, angle_min, angle_increment, range_min, range_max, t_end, scan_time, pose):
    rg = np.asarray(ranges, np.float64)
    n = len(rg)
    T = scan_time if 0.05 < scan_time < 0.3 else 0.1
    a, ti = bin_times(n, angle_min, angle_increment, t_end, T)
    tm = t_end - T / 2
    ok = np.isfinite(rg) & (rg > range_min) & (rg < range_max)
    if not ok.any():
        return list(rg), tm, 0.0
    X, Y, Th = pose(ti[ok])
    x0, y0, th0 = pose(np.array([tm]))
    x0, y0, th0 = float(x0[0]), float(y0[0]), float(th0[0])
    px, py = rg[ok] * np.cos(a[ok]), rg[ok] * np.sin(a[ok])
    wx = X + np.cos(Th) * px - np.sin(Th) * py
    wy = Y + np.sin(Th) * px + np.cos(Th) * py
    dx, dy = wx - x0, wy - y0
    c, s = math.cos(-th0), math.sin(-th0)
    qx, qy = c * dx - s * dy, s * dx + c * dy
    vv = np.hypot(qx, qy)
    kk = np.round((np.arctan2(qy, qx) - angle_min) / angle_increment).astype(np.int64) % n
    out = np.full(n, np.inf)
    order = np.argsort(-vv)                          # write far first so the nearest point in a bin wins
    out[kk[order]] = vv[order]
    keep_nan = ~np.isfinite(rg) & np.isnan(rg)
    out[keep_nan & ~np.isfinite(out)] = np.nan       # missing-slice wedges stay NaN (no data, not "no return")
    return [float(v) for v in out], tm, float(np.max(np.abs(Th - th0)))


class OdomHistory:
    """Short odom->base_link history with linear interpolation (and up to MAX_EXTRAP_S extrapolation)."""
    MAX_EXTRAP_S = 0.15

    def __init__(self, keep_s=3.0):
        self.keep_s = keep_s
        self.t, self.x, self.y, self.th = [], [], [], []

    def add(self, t, x, y, yaw):
        if self.t and t <= self.t[-1]:
            if t < self.t[-1] - 1.0:
                self.t, self.x, self.y, self.th = [], [], [], []   # clock jump: start over
            else:
                return
        if self.th:
            yaw = self.th[-1] + math.atan2(math.sin(yaw - self.th[-1]), math.cos(yaw - self.th[-1]))
        self.t.append(t); self.x.append(x); self.y.append(y); self.th.append(yaw)
        while self.t and self.t[-1] - self.t[0] > self.keep_s:
            self.t.pop(0); self.x.pop(0); self.y.pop(0); self.th.pop(0)

    def covers(self, t0, t1):
        return len(self.t) >= 2 and self.t[0] <= t0 and t1 <= self.t[-1] + self.MAX_EXTRAP_S

    def pose(self, t):
        T = np.asarray(self.t)
        t = np.asarray(t, np.float64)
        out = []
        for v in (self.x, self.y, self.th):
            V = np.asarray(v)
            r = np.interp(t, T, V)
            late = t > T[-1]
            if late.any():
                slope = (V[-1] - V[-2]) / max(T[-1] - T[-2], 1e-3)
                r = np.where(late, V[-1] + slope * (t - T[-1]), r)
            out.append(r)
        return out[0], out[1], out[2]
