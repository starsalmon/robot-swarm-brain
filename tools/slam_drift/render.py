#!/usr/bin/env python3
"""Render replay maps side by side with their /pose track and mapscore numbers.
usage: render.py OUT_PNG NAME1 [NAME2 ...]   (reads NAME.pgm/.yaml/.json from the current dir)"""
import sys, json, re, math
import numpy as np, cv2
sys.path.insert(0, __import__('os').path.dirname(__file__))
from mapscore import load as mload, score
def jstats(js):
    mo = np.array(js.get('mo', []))
    if len(mo) < 3: return {}
    dy = np.degrees(np.abs(np.angle(np.exp(1j * np.diff(mo[:, 3])))))
    return {'mo_jumps_gt2deg': int((dy > 2).sum()), 'mo_jump_max_deg': round(float(dy.max()), 1), 'mo_final_yaw_deg': round(float(np.degrees(mo[-1, 3])), 1)}
def panel(name, H=700):
    a = cv2.imread(name + '.pgm', cv2.IMREAD_UNCHANGED); y = open(name + '.yaml').read()
    res = float(re.search(r'resolution:\s*([\d.]+)', y).group(1)); org = [float(v) for v in re.search(r'origin:\s*\[([^\]]+)\]', y).group(1).split(',')[:2]]
    img = cv2.cvtColor(a, cv2.COLOR_GRAY2BGR)
    try:
        js = json.load(open(name + '.json')); P = np.array(js['pose'])
        if len(P):
            px = ((P[:, 1] - org[0]) / res).astype(int); py = (a.shape[0] - 1 - (P[:, 2] - org[1]) / res).astype(int)
            for i in range(1, len(px)):
                c = int(255 * i / len(px)); cv2.line(img, (px[i - 1], py[i - 1]), (px[i], py[i]), (255 - c, 60, c), 1)
    except Exception: js = {}
    s = H / img.shape[0]; img = cv2.resize(img, (int(img.shape[1] * s), H), interpolation=cv2.INTER_AREA)
    occ, free, _ = mload(name); sc = score(occ, free); sc.update(jstats(js))
    bar = np.full((70, img.shape[1], 3), 255, np.uint8)
    cv2.putText(bar, name, (6, 20), cv2.FONT_HERSHEY_SIMPLEX, 0.6, (0, 0, 0), 2)
    cv2.putText(bar, f"double {sc['double_frac']:.3f}  thick {sc['thick_cm']}cm  w/f {sc['wall_per_free']:.3f}", (6, 42), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 0, 160), 1)
    if 'mo_jumps_gt2deg' in sc:
        cv2.putText(bar, f"map->odom jumps>2deg {sc['mo_jumps_gt2deg']}  max {sc['mo_jump_max_deg']}  final {sc['mo_final_yaw_deg']}deg", (6, 62), cv2.FONT_HERSHEY_SIMPLEX, 0.45, (0, 100, 0), 1)
    return np.vstack([bar, img]), sc
if __name__ == '__main__':
    ps, out = [], {}
    for n in sys.argv[2:]:
        p, sc = panel(n); ps.append(p); out[n] = sc; print(n, json.dumps(sc))
    H = max(p.shape[0] for p in ps); ps = [np.vstack([p, np.full((H - p.shape[0], p.shape[1], 3), 255, np.uint8)]) for p in ps]
    cv2.imwrite(sys.argv[1], np.hstack([np.hstack([p, np.full((H, 8, 3), 200, np.uint8)]) for p in ps]))
