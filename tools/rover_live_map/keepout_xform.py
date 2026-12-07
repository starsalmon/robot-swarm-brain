#!/usr/bin/env python3
"""Move keep-out zones from a reference map frame into a fresh SLAM frame.
usage: keepout_xform.py OUT.json "RX RY RYAW_DEG" "FX FY FYAW_DEG" IN.json [IN.json ...]
R* = rover pose in the reference frame (e.g. a scan match on the base map), F* = the same instant in the fresh frame.
Each zone's "poly" (and "door") is mapped p_f = Rot(fyaw - ryaw) (p_r - r) + f."""
import json, math, sys
out, rp, fp, files = sys.argv[1], [float(v) for v in sys.argv[2].split()], [float(v) for v in sys.argv[3].split()], sys.argv[4:]
d = math.radians(fp[2] - rp[2]); c, s = math.cos(d), math.sin(d)
def tf(p):
    x, y = p[0] - rp[0], p[1] - rp[1]
    return [round(c * x - s * y + fp[0], 3), round(s * x + c * y + fp[1], 3)]
zones = []
for f in files:
    for z in json.load(open(f)).get("zones", []):
        z = dict(z); z["poly"] = [tf(p) for p in z["poly"]]
        if "door" in z: z["door"] = [tf(p) for p in z["door"]]
        zones.append(z)
json.dump({"frame": "map", "note": f"moved from {', '.join(files)} via ref {rp} -> fresh {fp}", "zones": zones}, open(out, "w"), indent=1)
print("keep-out moved to fresh frame:", ", ".join(z["name"] for z in zones))
