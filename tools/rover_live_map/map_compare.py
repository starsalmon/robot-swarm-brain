# Overlay two saved maps in one frame: black = both, red = only A (base), blue = only B; prints wall/free stats.
# Run in rover-lidar-slam: python3 map_compare.py <baseA> <mapB> <out.png>  (names under /maps/lidar)
import numpy as np, yaml, sys
from PIL import Image
L='/maps/lidar/'
def load(n):
    y=yaml.safe_load(open(L+n+'.yaml')); im=np.array(Image.open(L+n+'.pgm')); return im,y['resolution'],y['origin']
A,ra,oa=load(sys.argv[1]); B,rb,ob=load(sys.argv[2])
res=ra; x0=min(oa[0],ob[0]); y0=min(oa[1],ob[1]); x1=max(oa[0]+A.shape[1]*res,ob[0]+B.shape[1]*res); y1=max(oa[1]+A.shape[0]*res,ob[1]+B.shape[0]*res)
W=int(round((x1-x0)/res))+2; H=int(round((y1-y0)/res))+2
def place(M,o):
    C=np.full((H,W),205,np.uint8); j=int(round((o[0]-x0)/res)); i=H-int(round((o[1]-y0)/res))-M.shape[0]; C[i:i+M.shape[0], j:j+M.shape[1]]=M; return C
a=place(A,oa); b=place(B,ob)
oca=a<100; ocb=b<100; fa=a>250; fb=b>250
img=np.full((H,W,3),255,np.uint8); img[~(fa|fb)]=(200,200,200)
img[oca&~ocb]=(220,0,0); img[ocb&~oca]=(0,90,255); img[oca&ocb]=(0,0,0)
Image.fromarray(img).resize((W*2,H*2),Image.NEAREST).save(L+sys.argv[3])
try:
    from scipy.ndimage import binary_dilation
except ImportError:
    def binary_dilation(m,iterations=1):
        r=m.copy()
        for _ in range(iterations):
            s=r.copy(); s[1:]|=r[:-1]; s[:-1]|=r[1:]; s[:,1:]|=r[:,:-1]; s[:,:-1]|=r[:,1:]; r=s
        return r
d=binary_dilation(oca,iterations=2); newocc=ocb&~d
print('res',res,'i',A.shape,oa,'k',B.shape,ob)
print('occ i',oca.sum(),'occ k',ocb.sum(),'k occ >10cm from any i wall',newocc.sum(),'%.1f%%'%(100*newocc.sum()/ocb.sum()))
print('free i %.1f m2, k %.1f m2, new free %.1f m2'%(fa.sum()*res*res, fb.sum()*res*res, (fb&~fa).sum()*res*res))
