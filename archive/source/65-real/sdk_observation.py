"""65's SDK sensor adapter. Never changes the robot's control mode or publishes commands."""
import json
from pathlib import Path
import numpy as np
try:
    import cv2
except ImportError:
    cv2=None
from PIL import Image
from scipy.ndimage import distance_transform_edt, map_coordinates
from scipy.spatial.transform import Rotation as R
from robot import BASE,CAL
from vision import HEAD,ROT,K,WIDTH,HEIGHT

SERIAL="CONFIGURE_DEVICE_SERIAL"
SIDES=("left","right")
STREAMS=("head","depth","left","right","left_arm","right_arm","left_grip","right_grip")


class ObservationFault(ValueError):
    pass


def check_source(meta):
    for field,ref in (("head",HEAD),("depth",CAL["depth"][0]),
                      ("leftbase",BASE[0]),("armbase",BASE[1])):
        pos,quat=meta[field]
        if not np.isfinite([*pos,*quat]).all() or abs(np.linalg.norm(quat)-1)>.001:
            raise ObservationFault("invalid TF")
        if np.linalg.norm(np.subtract(pos,ref))>.003:
            raise ObservationFault("unverified transform: "+field)
        expected=ROT if field in ("head","depth") else np.eye(3)
        if (R.from_quat(quat)*R.from_matrix(expected).inv()).magnitude()>np.deg2rad(.25):
            raise ObservationFault("unexpected optical or mount orientation")
    if not abs(float(meta["joints"]["lift_joint"])-.50)<.003:
        raise ObservationFault("different lift height requires refreshed calibration")
    for key,expected in (("ci","head_K"),("di","depth_K")):
        if not np.allclose(meta["intr"][key][0],CAL[expected],rtol=0,atol=.5):
            raise ObservationFault("unexpected intrinsics")
    if not np.allclose(meta["intr"]["di"][1],0) or not np.allclose(meta["intr"]["ci"][1],CAL["head_D"]):
        raise ObservationFault("different lens model")


class Readback:
    """Per-session frame ordering. All source stamps must use the same SDK clock."""
    def __init__(self):
        self.previous=None
        self.fault=False

    def check(self,serial,mode_ok,stamps,now,recording,*,max_age=.30,max_skew=.10):
        if self.fault:
            raise ObservationFault("fault latched; reacquire after SDK revalidation")
        self.fault=True
        if serial!=SERIAL or mode_ok is not True or recording is not True:
            raise ObservationFault("device, SDK mode or recorder unavailable")
        if set(stamps)!=set(STREAMS):
            raise ObservationFault("missing SDK stream")
        values=np.array([stamps[k] for k in STREAMS],float)
        if not np.isfinite([now,*values]).all() or min(values)<=0:
            raise ObservationFault("invalid source time")
        if max(values)>now or now-min(values)>max_age or np.ptp(values)>max_skew:
            raise ObservationFault("stale or unsynchronized streams")
        if self.previous is not None and np.any(values<=self.previous):
            raise ObservationFault("repeated or regressing SDK frame")
        self.previous=values
        self.fault=False


def remap(rgb,u,v):
    if cv2 is not None:
        return cv2.remap(rgb,u.astype(np.float32),v.astype(np.float32),cv2.INTER_LINEAR)
    return np.stack([map_coordinates(rgb[:,:,i],[v,u],order=1,mode="constant")
                     for i in range(3)],axis=-1)


def wrist_view(rgb,side):
    if rgb.shape!=(480,640,3):
        raise ObservationFault("wrist image shape")
    cam=CAL["wrist"][side]
    k=np.asarray(cam["K"]).reshape(3,3)
    v,u=np.indices((360,480))
    x=(u-239.5)/(.75*k[0,0])
    y=(v-179.5)/(.75*k[1,1])
    radius=np.hypot(x,y)
    theta=np.arctan(radius)
    scale=theta*(1+sum(d*theta**(2*n+2) for n,d in enumerate(cam["D"])))/radius
    return remap(rgb,k[0,0]*x*scale+k[0,2],k[1,1]*y*scale+k[1,2])


def align(rgb,raw,meta):
    """Register 16-bit depth by calibrated optical rays and z-buffer; no resize of depth."""
    if raw.shape!=(400,640) or raw.dtype!=np.uint16 or rgb.shape!=(720,1280,3):
        raise ObservationFault("unexpected head frame size or depth units")
    valid=(raw>250)&(raw<1500)
    if valid.sum()<5000:
        raise ObservationFault("insufficient depth")
    kd=np.asarray(meta["intr"]["di"][0]).reshape(3,3)
    r,c=np.nonzero(valid)
    z=raw[valid]*.001
    xyz=np.stack([(c-kd[0,2])*z/kd[0,0],(r-kd[1,2])*z/kd[1,1],z],1)
    t,q=meta["depth"]
    xyz=(xyz@R.from_quat(q).as_matrix().T+t-HEAD)@ROT
    col,row,dist=xyz.T
    u=np.rint(col*K[0,0]/dist+K[0,2]-.5).astype(int)
    v=np.rint(row*K[1,1]/dist+K[1,2]-.5).astype(int)
    keep=(u>=0)&(v>=0)&(u<WIDTH)&(v<HEIGHT)&(dist>.25)&(dist<1.5)
    plane=np.full((HEIGHT,WIDTH),65535,dtype=np.uint16)
    np.minimum.at(plane,(v[keep],u[keep]),np.rint(1000*dist[keep]).astype(np.uint16))
    gap,nearest=distance_transform_edt(plane==65535,return_indices=True)
    plane=np.where(gap<=1.42,plane[tuple(nearest)],0).astype(np.uint16)
    kc,d=meta["intr"]["ci"]
    kc=np.asarray(kc).reshape(3,3)
    y,x=np.indices((HEIGHT,WIDTH))
    x=(x+.5-K[0,2])/K[0,0]
    y=(y+.5-K[1,2])/K[1,1]
    rr=x*x+y*y
    radial=(1+d[0]*rr+d[1]*rr**2+d[4]*rr**3)/(1+d[5]*rr+d[6]*rr**2+d[7]*rr**3)
    a=x*radial+2*d[2]*x*y+d[3]*(rr+2*x*x)
    b=y*radial+2*d[3]*x*y+d[2]*(rr+2*y*y)
    return remap(rgb,a*kc[0,0]+kc[0,2],b*kc[1,1]+kc[1,2]),plane


def convert(meta,raw,views):
    check_source(meta)
    head,depth=align(views["head"],raw,meta)
    packet=dict(head=head,depth=depth)
    for i,side in enumerate(SIDES):
        packet[side]=wrist_view(views[side],i)
    j=meta["joints"]
    packet["q"]=np.asarray([[j[f"{s}_arm_joint{i}"] for i in range(1,7)] for s in SIDES])
    packet["grip"]=np.asarray([j[s+"_arm_gripper"] for s in SIDES])
    if not np.isfinite(packet["q"]).all() or not np.isfinite(packet["grip"]).all():
        raise ObservationFault("nonfinite feedback")
    return packet


def archive(path):
    """Historical stills often lack source stamps. Never synthesize a live receipt."""
    path=Path(path)
    meta=json.loads((path/"meta.json").read_bytes())
    depth=np.fromfile(path/"0.raw","<u2").reshape(meta["hw"])
    views={k:np.asarray(Image.open(path/(k+".jpg")).convert("RGB")) for k in ("head",*SIDES)}
    return convert(meta,depth,views)
