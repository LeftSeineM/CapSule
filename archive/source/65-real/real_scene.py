"""SDK still-image perception. Results are head-frame estimates for wrist cross-checking."""
import numpy as np
from scipy.ndimage import label, binary_closing, binary_opening
from scipy.optimize import least_squares
from vision import HEAD, K, ROT, cloud, DIMS, rays, table, find_top
from evidence import Hold


def silhouette(uv,kind,plane):
    # Fit all eight nominal corners. The front face of a post shifts the
    # image centroid by several pixels relative to its real top center.
    angle=np.arange(48)*np.pi/24
    normals=np.stack([np.cos(angle),np.sin(angle)])
    bounds=np.percentile(uv@normals,99.7,axis=0)
    length,width,height=DIMS[kind]
    corners=np.array([[u,v,z] for u in (-length/2,length/2)
                      for v in (-width/2,width/2) for z in (plane,plane+height)])
    u,v=uv.mean(axis=0).round().astype(int)
    ray=rays[v,u]
    center=HEAD+ray*((plane+height/2-HEAD[2])/ray[2])
    def residual(args):
        x,y,theta=args
        c,s=np.cos(theta),np.sin(theta)
        xyz=corners.copy()
        xyz[:,:2]=corners[:,:2]@np.array([[c,s],[-s,c]])+[x,y]
        screen=(xyz-HEAD)@ROT@K.T
        outline=screen[:,:2]/screen[:,2:3]-.5
        return (outline@normals).max(axis=0)-bounds
    starts=np.linspace(0,np.pi,8,endpoint=False)
    values=sorted((np.linalg.norm(residual([*center[:2],theta])),theta) for theta in starts)
    fit=min((least_squares(residual,[*center[:2],t],max_nfev=30) for _,t in values[:2]),
            key=lambda x:x.cost)
    x,y,theta=fit.x
    return np.array([x,y]),np.array([np.cos(theta),np.sin(theta)]),float(np.sqrt(np.mean(fit.fun**2)))


def detect(packet):
    xyz=cloud(packet["depth"])
    ground=table(xyz)
    head=packet["head"]
    r,g,b=head.astype(float).transpose(2,0,1)
    wood=(r-b>15)&(r-g>3)&(r>95)&(g>b)&(rays[:,:,2]<-.36)
    groups,count=label(binary_closing(binary_opening(wood),iterations=2))
    found=[]
    for n in range(1,count+1):
        mask=groups==n
        if mask.sum()<90:
            continue
        z=xyz[mask,2]-ground
        z=z[(z>-.010)&(z<.060)]
        if len(z)<60:
            continue
        hi=float(np.quantile(z,.92))
        if hi<.005:
            continue
        uv=np.argwhere(mask)[:,::-1]
        sizes=("short","long") if np.ptp(uv[:,0])>95 else ("post","cap")
        fits=[]
        for kind in sizes:
            xy,axis,rms=silhouette(uv,kind,ground)
            if rms>3.5 or not .34<xy[0]<1.04 or abs(xy[1])>.53:
                continue
            err=abs(hi-DIMS[kind][2])
            if err>.016:
                continue
            fits.append((rms+350*err,dict(kind=kind,xy=xy,axis=axis,rms_px=rms,
                                         height=hi,base=ground,top=ground+DIMS[kind][2])))
        if fits:
            found.append(min(fits,key=lambda f:f[0])[1])
    green=(g>1.15*b)&(g>1.28*r)&(g>20)
    roof=find_top(xyz,head,"roof",ground)
    for obj in roof:
        near=np.linalg.norm(xyz[:,:,:2]-obj["xy"],axis=2)<.05
        if (near&green).sum()>50 and (near&(xyz[:,:,2]>ground+.020)&green).sum()>18:
            found.append(obj)
    return ground,found


def inventory(packet):
    z,objects=detect(packet)
    if sorted(o["kind"] for o in objects)!=sorted(["post"]*4+["cap","roof","short","long"]):
        raise Hold("re-observe incomplete inventory")
    return z,objects
