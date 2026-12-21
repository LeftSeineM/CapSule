"""EX001 sensor-only local control and relative target geometry."""
import numpy as np
from robot import CAL, TCP, fk, plan, LOOK, DIMS
from evidence import Hold
from vision import cloud, find_top
from vision import rectangle
from scipy.ndimage import label, binary_opening


def measure(data,side,obj):
    frame=data[("left","right")[side]]
    p,r=fk(side,data["q"][side])
    transform=np.array(CAL["wrist"][side]["T"]).reshape(4,4)
    center=p+r@(transform[:3,3]-TCP)
    rotation=r@transform[:3,:3]
    intrinsic=np.array(CAL["wrist"][side]["K"]).reshape(3,3)
    f=.75*(intrinsic[0,0]+intrinsic[1,1])/2
    red,green,blue=frame.astype(float).transpose(2,0,1)
    groups,n=label(binary_opening((red-blue>28)&(red>155)&(green>blue)))
    candidates=[]
    for k in range(1,n+1):
        v,u=np.nonzero(groups==k)
        if len(u)<500 or min(u.min(),v.min(),479-u.max(),359-v.max())<2:
            continue
        rays=np.stack([(u+.5-240)/f,(v+.5-180)/f,np.ones(len(u))],axis=1)@rotation.T
        if rays[:,2].max()>-.15:
            continue
        xyz=center+rays*((obj["top"]-center[2])/rays[:,2,None])
        xy,axis,extent=rectangle(xyz[:,:2])
        if np.max(np.abs(np.subtract(extent,DIMS["post"][:2])))>.007:
            continue
        if axis@obj["axis"]<0:
            axis=-axis
        angle=np.arctan2(axis[1],axis[0])-np.arctan2(obj["axis"][1],obj["axis"][0])
        angle=np.arctan2(np.sin(angle),np.cos(angle))
        if np.linalg.norm(xy-obj["xy"])<.015 and abs(angle)<np.deg2rad(12):
            candidates.append((xy,axis,angle,extent))
    if len(candidates)!=1:
        raise Hold("wrist post ambiguous or occluded")
    return candidates[0]


def align(link,obj,goal,angle,routes,opened,tag,event):
    side,=routes
    for iteration in range(4):
        # The renderer can present the previous pose on the first post-motion packet.
        link.sense()
        for sample in range(5):
            link.save(f"{tag}_wrist{iteration}_{sample}")
            try:
                xy,axis,yaw,extent=measure(link.image,side,obj)
                break
            except Hold:
                event("wrist_recheck",sample=sample,stamp=link.image["stamp"])
                if sample==4:
                    raise
                link.sense()
        offset=xy-obj["xy"]
        gap=float(np.linalg.norm(offset))
        event("wrist",step=link.sequence,side=side,iteration=iteration,
              center_mm=gap*1000,yaw_deg=np.degrees(yaw),extent=extent)
        if gap<=.0015 and abs(yaw)<=np.deg2rad(2):
            return obj,routes
        if iteration==3:
            raise Hold("wrist residual did not converge")
        gain=min(.8,.005/max(gap,1e-6),np.deg2rad(4)/max(abs(yaw),1e-6))
        theta=np.arctan2(obj["axis"][1],obj["axis"][0])+gain*yaw
        update=dict(obj,xy=obj["xy"]+gain*offset,axis=np.array([np.cos(theta),np.sin(theta)]))
        new=plan(update,goal,angle)
        if set(new)!={side} or np.max(abs(new[side]["qs"][1]-routes[side]["qs"][1]))>.16:
            raise Hold("servo would switch arm or IK branch")
        q=LOOK.copy()
        q[side]=new[side]["qs"][1]
        link.move("correct",[(q,opened,.18)])
        obj,routes=update,new


def observe_pair(link,placed,bottom,offset,event):
    image=link.sense()
    objects=find_top(cloud(image["depth"]),image["head"],"post",bottom)
    measured=[]
    for previous in placed:
        candidates=[o for o in objects if np.linalg.norm(o["xy"]-previous["xy"])<.012]
        if len(candidates)!=1:
            raise Hold("support not visible after placement")
        measured.append(candidates[0])
    span=np.linalg.norm(measured[0]["xy"]-measured[1]["xy"])
    event("pair",span_mm=span*1000,error_mm=abs(span-2*offset)*1000,posts=measured)
    if abs(span-2*offset)>.012:
        raise Hold("support spacing outside target")
    return measured
