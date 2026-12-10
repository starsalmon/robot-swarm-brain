import numpy as np, math, os, sys
p=sys.argv[1]
d=np.load(p)
cells=set(map(tuple, d["cells"].tolist()))
before=len(cells)
cx, cy = math.floor(8.28/0.05), math.floor(6.61/0.05)
r=int(math.ceil(1.25/0.05))
added=0
for dx in range(-r, r+1):
    for dy in range(-r, r+1):
        if dx*dx+dy*dy <= r*r:
            t=(cx+dx, cy+dy)
            if t not in cells:
                cells.add(t); added+=1
arr=np.array(sorted(cells), np.int32).reshape(-1,2)
tmp=p+".tmp"
np.savez_compressed(tmp, cells=arr)
os.replace(tmp, p)
print(f"keepout center_cell=({cx},{cy}) r_cells={r} r_m=1.25 before={before} added={added} after={len(cells)} visited_m2={len(cells)*0.05*0.05:.2f}")
