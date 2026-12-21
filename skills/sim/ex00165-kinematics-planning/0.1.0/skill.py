"""Controller-side kinematics, defined entirely by a prior robot calibration."""
from pathlib import Path
import json
import numpy as np
from scipy.spatial.transform import Rotation as R
from scipy.optimize import least_squares

CAL=json.loads(Path(__file__).with_name("calibration.json").read_text())
DIMS=CAL["dims"]
BASE,HOME,AXES,LINKS,TCP,LIMIT=[np.asarray(CAL[k]) for k in ("base","home","axes","links","tcp","limits")]
LOOK=np.array([[.65,.40,-.40,0.,0.,0.],[-.65,.40,-.40,0.,0.,0.]])


def fk(side,q):
    p=BASE[side].copy()
    r=np.eye(3)
    for v,t in zip(LINKS,R.from_rotvec(AXES*np.asarray(q)[:,None]).as_matrix()):
        p+=r@v
        r=r@t
    return p+r@TCP,r


def solve(side,target,orient,seed):
    def residual(q):
        p,r=fk(side,q)
        return np.r_[p-target,.18*R.from_matrix(orient.T@r).as_rotvec()]
    lo,hi=LIMIT[0]+.025,LIMIT[1]-.025
    fit=least_squares(residual,np.clip(seed,lo,hi),bounds=(lo,hi),max_nfev=65,
                      ftol=1e-9,gtol=1e-9,xtol=1e-9)
    if np.linalg.norm(fit.fun[:3])>.0015 or np.linalg.norm(fit.fun[3:])>.003:
        raise ValueError("IK outside transfer tolerance")
    return fit.x


def basis(direction,closing):
    x=direction/np.linalg.norm(direction)
    y=closing-x*np.dot(closing,x)
    y/=np.linalg.norm(y)
    return np.stack([x,y,np.cross(x,y)],axis=1)


def plan_arm(side,src,dst,along,tilt,flip,bias,is_board,turn,roof=False,compact=False):
    a=np.r_[along,0.]
    if not is_board and not roof and a[0]<0:
        a=-a
    if is_board:
        a=a*(1 if side==1 else -1)
    angle=np.deg2rad(tilt)
    direction=np.sin(angle)*a+[bias,0.,-np.cos(angle)]
    direction/=np.linalg.norm(direction)
    orient=basis(direction,flip*np.cross([0.,0.,1.],a))
    seed=np.array([0.,2.35,-2.05,1.2,0.,flip*1.25])
    high=max(src[2],dst[2])+(.030 if compact else .045 if roof else .095)
    waypoints=[(src-.10*direction,orient),(src-.04*direction,orient),(src,orient),
               (src+[0,0,.046],orient),(np.r_[src[:2],high],orient)]
    for t in np.linspace(0,1,9)[1:]:
        rot=R.from_euler("z",t*turn).as_matrix()@orient
        waypoints.append((np.r_[src[:2]*(1-t)+t*dst[:2],high],rot))
    if compact:
        # Retract vertically first, then follow the approach axis away from the ridge.
        waypoints.extend([(dst+[0,0,.022],rot),(dst,rot),(dst+[0,0,.030],rot),
                          (dst-.054*rot[:,0],rot)])
    else:
        waypoints.extend([(dst+[0,0,.035],rot),(dst,rot),(dst+[0,0,.048],rot),
                          (dst-.080*rot[:,0] if roof else dst+[0,0,.10],rot)])
    qs=[]
    for pos,rot in waypoints:
        q=solve(side,pos,rot,seed)
        if qs and np.max(np.abs(q-seed))>.76:
            raise ValueError("joint branch changed")
        qs.append(q)
        seed=q
    return np.array(qs)


def plan(obj,goal,goal_angle=None):
    kind=obj["kind"]
    axis=np.array(obj["axis"])
    axis/=np.linalg.norm(axis)
    if axis[np.abs(axis).argmax()]<0:
        axis=-axis
    ridge_yaw=np.arctan2(axis[1],axis[0])
    if kind=="roof":
        axis=np.array([axis[1],-axis[0]])
    board=kind in ("long","short")
    span={"long":.12,"short":.061}.get(kind,0)
    height={"post":.022,"long":.013,"short":.013,"cap":.010,"roof":.020}[kind]
    turn=0 if goal_angle is None else (goal_angle-np.arctan2(axis[1],axis[0])+np.pi/2)%np.pi-np.pi/2
    if kind=="roof":
        turn=(goal_angle-ridge_yaw)%np.pi
        if turn>np.pi*.75:
            turn-=np.pi
    if kind=="cap":
        turn=(goal_angle-ridge_yaw)%np.pi-np.pi
        if turn<-.75*np.pi:
            turn+=np.pi
    target_axis=R.from_euler("z",turn).apply(np.r_[axis,0])[:2]
    sides=[0,1] if board else [int(obj["xy"][1]<0)]
    routes={}
    for side in sides:
        sign=1 if side==0 else -1
        start=np.r_[obj['xy']+axis*span*sign,obj['base']+height]
        stop=np.array(goal)+np.r_[target_axis*span*sign,height+.0018]
        options=[]
        from itertools import product
        final_roof=kind=="roof" and abs(axis[0])>abs(axis[1])
        if final_roof:
            candidates=product((58,55,60,62,52), (0.,.06))
        elif kind=="roof":
            candidates=product((44,40,36,48,32,24),(.18,.22,.26,.30,.32))
        elif kind=="cap":
            candidates=product((55,52,58,60,64), (0.,))
        else:
            candidates=product(([24,32,18,40,48] if board else [26,35,44,54,20,62]),([.15,.23,0.] if board else [0.]))
        for tilt,bias in candidates:
            for flip in (1,-1):
                try:
                    qs=plan_arm(side,start,stop,axis,tilt,flip,bias,board,turn,
                                kind=="roof",final_roof or kind=="cap")
                except ValueError:
                    continue
                cost=np.linalg.norm(qs[0]-LOOK[side])+.015*abs(tilt-26)
                options.append((cost,tilt,flip,qs))
            if options:
                break
        if not options:
            raise ValueError(f"no reachable path for {kind} side {side}")
        _,tilt,flip,qs=min(options,key=lambda o:o[0])
        routes[side]=dict(tilt=tilt,flip=flip,qs=qs)
    return routes
