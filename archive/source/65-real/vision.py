"""Metric perception using aligned head RGB-D and calibration only."""
import numpy as np
from scipy.ndimage import label, binary_closing, binary_opening
from scipy.spatial import ConvexHull
from robot import CAL, DIMS
WIDTH,HEIGHT=640,360
HEAD=np.array(CAL['head'])
ROT=np.array(CAL['rotation'])
K=np.asarray(CAL['head_K']).reshape(3,3)
K[:2]*=.5
K[0,2],K[1,2]=WIDTH/2,HEIGHT/2
K[0,0]=K[1,1]=(K[0,0]+K[1,1])/2

v,u=np.indices((HEIGHT,WIDTH))
rays=np.stack([(u+.5-K[0,2])/K[0,0],(v+.5-K[1,2])/K[1,1],np.ones_like(u)],axis=2)@ROT.T


def cloud(depth):
    return HEAD+rays*depth[:,:,None]*.001


def table(points):
    valid=(points[:,:,0]>.37)&(points[:,:,0]<1.06)&(np.abs(points[:,:,1])<.5)
    values=points[valid,2]
    hist,bins=np.histogram(values,bins=np.arange(.45,1.01,.002))
    z=bins[hist.argmax()]+.001
    plane=values[np.abs(values-z)<.005]
    if len(plane)<8000:
        raise ValueError("table plane not visible")
    return float(np.median(plane))


def rectangle(xy):
    hull=xy[ConvexHull(xy).vertices]
    edges=np.roll(hull,1,axis=0)-hull
    best=None
    for axis in edges/np.linalg.norm(edges,axis=1)[:,None]:
        rot=np.array([axis,[-axis[1],axis[0]]])
        box=hull@rot.T
        low,high=box.min(0),box.max(0)
        sizes=high-low
        if best is None or sizes.prod()<best[0]:
            unit=rot[sizes.argmax()]
            if unit[np.abs(unit).argmax()]<0:
                unit=-unit
            best=(sizes.prod(),(low+high)@rot/2,unit,sorted(sizes,reverse=True))
    return best[1:]


def find_top(points, rgb, kind, bottom):
    length,width,height=DIMS[kind]
    top=bottom+height
    error=np.abs(points[:,:,2]-top)
    mask=(error<.0035)&(points[:,:,0]>.335)&(points[:,:,0]<1.09)&(np.abs(points[:,:,1])<.54)
    if kind=="roof":
        red,green,blue=np.moveaxis(rgb.astype(float),2,0)
        mask=(green>red*1.45)&(green>blue*1.12)&(points[:,:,2]>bottom+.003)&(points[:,:,2]<top+.006)
    groups,count=label(binary_opening(binary_closing(mask)))
    out=[]
    for tag in range(1,count+1):
        visible=mask&(groups==tag)
        if visible.sum()<60:
            continue
        xyz=points[visible]
        xy,axis,sizes=rectangle(xyz[:,:2])
        if kind=="roof":
            if not (.023<sizes[0]<.085 and sizes[1]>.012):
                continue
            # Fit the visible ridge along the highest strip.
            band=xyz[xyz[:,2]>np.percentile(xyz[:,2],76),:2]
            if len(band)<10:
                continue
            axis=np.linalg.eigh(np.cov(band.T))[1][:,-1]
            if axis[0]<0:
                axis=-axis
            xy=np.median(band,axis=0)
        elif abs(sizes[0]-length)>.009 or abs(sizes[1]-width)>.009:
            continue
        out.append(dict(kind=kind,xy=xy,axis=axis,base=bottom,top=top,extent=sizes,pixels=int(visible.sum())))
    return out


def scan(img):
    xyz=cloud(img['depth'])
    z=table(xyz)
    objects=[]
    for kind in DIMS:
        objects+=find_top(xyz,img["head"],kind,z)
    return z,objects


if __name__=="__main__":
    import sys
    z,objects=scan(np.load(sys.argv[1]))
    print("table",z)
    for obj in objects:
        print(obj["kind"],np.round(obj["xy"],4),np.round(obj["axis"],3),np.round(obj["extent"],3))
