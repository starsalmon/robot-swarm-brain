"""Drive-board model for the offline tests (no robot): what the Rover does with a /cmd_vel. Used by test_spin.py and test_run_loop.py.
Firmware mix (rover_cmd_mix.cpp): |v| < 0.04 with |w| >= 0.06 is an in-place spin (equal and opposite wheels, 18-30 % of the usable band);
|v| < 0.04 below that stops; rolling is an arc with the turn capped at min(0.06, 0.45 v). The wheel differential ramps at 0.5 /s up and
0.42 /s down; commands arrive RATE seconds late. RATE_PER_BAND: yaw rate (rad/s) per unit of wheel differential (a 0.2 spin turns ~3 rad/s)."""
import math
from collections import deque

RATE_PER_BAND = 15.0


def target_rate(v, w, per_band=RATE_PER_BAND):
    if abs(w) < 0.005: return 0.0
    if abs(v) < 0.04:
        return math.copysign(min(max(abs(w), 0.18), 0.30), w) * per_band if abs(w) >= 0.06 else 0.0
    return math.copysign(min(0.06, 0.45 * abs(v), abs(w)), w) * per_band


class Board:
    def __init__(s, per_band=RATE_PER_BAND, latency=0.1):
        s.per_band = per_band; s.latency = latency; s.rate = 0.0; s.hist = deque()

    def step(s, t, cmd, dt):
        """cmd = (v, w) as last received at time t. Returns (v used, yaw rate) after dt."""
        s.hist.append((t, cmd))
        while len(s.hist) > 2 and s.hist[1][0] <= t - s.latency: s.hist.popleft()
        past = s.hist[0][1] if s.hist[0][0] <= t - s.latency else (0.0, 0.0)
        tgt = target_rate(past[0], past[1], s.per_band); lim = (0.5 if abs(tgt) > abs(s.rate) else 0.42) * s.per_band
        s.rate += max(-lim * dt, min(lim * dt, tgt - s.rate))
        return past[0], s.rate

    def stop(s): s.rate = 0.0
