#!/usr/bin/env python3
from PIL import Image, ImageDraw
import csv, os
base = "/maps/lidar/house_run3_20261114_1522"
track = "/maps/lidar/house_run/track_20261114_run3.csv"
out = "/maps/lidar/house_run/rover_route_20261114_1522.png"
# parse yaml
meta = {}
for ln in open(base + ".yaml"):
    if ":" in ln:
        k,v = ln.split(":",1)
        meta[k.strip()] = v.strip()
res = float(meta["resolution"])
ox, oy = [float(x) for x in meta["origin"].strip("[]").split(",")[:2]]
img = Image.open(base + "_render.png").convert("RGB")
w, h = img.size
draw = ImageDraw.Draw(img)
def xy(x,y):
    ix = int(round((x - ox) / res))
    iy = int(round((y - oy) / res))
    # OccupancyGrid y-up, image y-down
    return ix, h - 1 - iy
pts=[]
for r in csv.reader(open(track)):
    if len(r)>=4 and r[2] not in ("None",""):
        try:
            pts.append((float(r[2]), float(r[3]), r[6] if len(r)>6 else ""))
        except: pass
# skip initial stale cluster if any huge jump
clean=[pts[0]]
for p in pts[1:]:
    if abs(p[0]-clean[-1][0])<2 and abs(p[1]-clean[-1][1])<2:
        clean.append(p)
    else:
        # new segment (teleport) - still draw later segments
        clean.append(p)
pix=[xy(p[0],p[1]) for p in pts]
# draw track
for a,b in zip(pix, pix[1:]):
    if abs(a[0]-b[0])<80 and abs(a[1]-b[1])<80:
        draw.line([a,b], fill=(220,40,40), width=2)
if pix:
    x,y=pix[0]
    draw.ellipse((x-4,y-4,x+4,y+4), fill=(40,180,40), outline=(0,80,0))
    x,y=pix[-1]
    draw.ellipse((x-5,y-5,x+5,y+5), fill=(40,80,220), outline=(0,0,80))
img.save(out)
print("wrote", out, "size", img.size, "pts", len(pts), "origin", ox, oy, "res", res)
