"""Waypoint-following geometry for rover_smooth_drive (pure functions, unit-tested in test_explore.py)."""
import math

WP_TOL = 0.35   # m: a waypoint this close counts as reached


def next_wp(wps, x, y, tol=WP_TOL):
    """Drop waypoints already reached (within tol) or passed: the rover is beyond wp0 along wp0->wp1.
    Without the 'passed' test a waypoint missed by more than tol pulls the rover back round in a loop."""
    while wps:
        if math.hypot(wps[0][0] - x, wps[0][1] - y) < tol: wps.pop(0); continue
        if len(wps) > 1:
            ax, ay = wps[1][0] - wps[0][0], wps[1][1] - wps[0][1]
            if (x - wps[0][0]) * ax + (y - wps[0][1]) * ay > 0 and math.hypot(wps[1][0] - x, wps[1][1] - y) < math.hypot(ax, ay) + tol:
                wps.pop(0); continue
        break
    return wps


def needs_face(want, dist, turn_r, face_deg=60.0):
    """True when a target `dist` m away at bearing `want` (rad) is off the rolling arc: the circle through it tangent to
    the nose has radius dist / (2 sin|want|), tighter than the rover can roll (turn_r), and it is more than face_deg off."""
    return abs(want) > math.radians(face_deg) and dist < 2 * turn_r * math.sin(min(abs(want), math.pi / 2))
