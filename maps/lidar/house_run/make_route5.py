from PIL import Image, ImageDraw
import csv, os
base = "/maps/lidar/house_run4_20261114_1725"
# render_map_png writes base_render.png; map_saver snapshot is base.png or house_final.png
render = base + "_render.png"
if not os.path.exists(render):
    render = "/maps/lidar/house_final.png"
track = "/maps/lidar/house_run/track_20261114_run5.csv"
out = "/maps/lidar/house_run/rover_route_20261114_1725.png"
meta = {}
for ln in open(base + ".yaml"):
    if ":" in ln:
        k,v = ln.split(":",1); meta[k.strip()] = v.strip()
res = float(meta["resolution"])
ox, oy = [float(x) for x in meta["origin"].strip("[]").split(",")[:2]]
hdr=open(base+".pgm","rb").read(64)
parts=hdr.split()
w_m,h_m=int(parts[1]),int(parts[2])
img = Image.open(render).convert("RGB")
w, h = img.size
sx, sy = w / w_m, h / h_m
print("map",w_m,h_m,"img",w,h,"scale",sx,sy,"render",render)
draw = ImageDraw.Draw(img)
def xy(x,y):
    ix = (x - ox) / res * sx
    iy = (y - oy) / res * sy
    return ix, h - 1 - iy
pts=[]
for r in csv.reader(open(track)):
    if r and r[0] in ("t","wall_t"): continue
    if len(r)>=4 and r[2] not in ("None",""):
        try: pts.append((float(r[2]), float(r[3])))
        except: pass
pix=[xy(p[0],p[1]) for p in pts]
for a,b in zip(pix, pix[1:]):
    if abs(a[0]-b[0])<80*sx and abs(a[1]-b[1])<80*sy:
        draw.line([a,b], fill=(220,40,40), width=max(2,int(sx)))
if pix:
    x,y=pix[0]
    rr=max(5,int(3*sx))
    draw.ellipse((x-rr,y-rr,x+rr,y+rr), fill=(40,180,40), outline=(0,80,0))
    x,y=pix[-1]
    rr=max(6,int(3.5*sx))
    draw.ellipse((x-rr,y-rr,x+rr,y+rr), fill=(40,80,220), outline=(0,0,80))
img.save(out)
print("wrote", out, "pts", len(pts))
