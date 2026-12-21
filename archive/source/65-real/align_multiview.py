"""Local cross-view recovery for an inconclusive grasp. No SDK, network or actuator calls."""
import math
import cv2
import numpy as np

from align import unit
from align_vision import grasp_review
from robot import DIMS, CAL, fk
from tower_perception import Wrist, depth_geometry, SCALE
from tower_support import board_surface


def angle_deg(a, b):
    a, b = unit(a), unit(b)
    angle = math.degrees(math.atan2(a[0]*b[1]-a[1]*b[0], a@b))
    return (angle + 90) % 180 - 90


def head_pixels(xyz):
    local = (np.asarray(xyz)-CAL["head"]) @ np.asarray(CAL["rotation"])
    uv, _ = cv2.projectPoints(local, np.zeros(3), np.zeros(3),
                              np.array(CAL["head_K"]).reshape(3,3), np.array(CAL["head_D"]))
    return uv.reshape(-1,2)


def footprint(center, axis, dims, z):
    along = unit(axis)
    normal = np.array([along[1], -along[0]])
    corners = np.array([[-1,-1],[1,-1],[1,1],[-1,1]]) * np.array(dims[:2])/2
    xy = np.array(center)[:2] + corners @ np.array([along, normal])
    return head_pixels(np.c_[xy,np.full(4,z)]).tolist()


def fit_edge(rows, values):
    """Robust line x(y). Return slope and intercept in the rectified metric view."""
    if len(rows) < 12 or np.ptp(rows) < 26:
        return None
    points = np.column_stack((rows,values)).astype(np.float32)
    vx,vy,x,y = cv2.fitLine(points, cv2.DIST_WELSCH,0,.01,.01).ravel()
    if abs(vx) < .9:
        return None
    keep = abs(values-(y+(rows-x)*vy/vx)) < 4
    if keep.sum() < max(12,len(rows)*.5) or np.ptp(rows[keep]) < 26:
        return None
    return np.polyfit(rows[keep],values[keep],1)


def edge_pair(view, dims):
    """Use chroma transitions, including objects whose region misses the centre pixel."""
    width = dims[1]*1000/SCALE
    rgb = view.astype(np.float32)
    chroma = cv2.GaussianBlur(rgb[:,:,2]-rgb[:,:,0],(9,9),2)
    cx,cy = (np.array(chroma.shape[::-1])-1)//2
    rows = np.arange(-135,136,2)
    x = np.arange(-int(width*.95),int(width*.95)+1)
    y = cy+rows[:,None]
    grad = chroma[y,cx+x+5]-chroma[y,cx+x-5]
    edges = []
    for sign in (-1,1):
        zone = (sign*x > .14*width) & (sign*x < .93*width)
        strength = -sign*grad[:,zone]
        idx = np.argmax(strength,axis=1)
        pos = x[zone][idx]
        valid = (strength.max(1)>6) & (chroma[cy+rows,cx+pos-sign*7] > 11)
        fit = fit_edge(rows[valid],pos[valid])
        if fit is None:
            return None
        edges.append(fit)
    slopes, offsets = np.asarray(edges).T
    if abs(np.diff(np.arctan(slopes))[0]) > math.radians(7):
        return None
    slope = slopes.mean()
    span = np.diff(offsets)[0]/math.hypot(1,slope)
    if abs(span/width-1) > .24:
        return None
    # Along the centre strip locate the near end. A neighbouring post off-axis
    # should not be mistaken for an edge on the held slab.
    local = np.arange(-cy+6,cy-5)
    xx = cx + np.rint(offsets.mean()+slope*local).astype(int)
    band = np.arange(-int(.23*span),int(.23*span)+1,3)
    if min(xx)+min(band)<0 or max(xx)+max(band)>=view.shape[1]:
        return None
    trace = np.median(chroma[cy+local[:,None],xx[:,None]+band],axis=1)
    diff = trace[12:]-trace[:-12]
    endpoints = []
    for sign in (-1,1):
        mask = (sign*local[6:-6] > (-15 if sign<0 else 20))
        strength = np.where(mask,-sign*diff,-np.inf)
        idx = np.argmax(strength)
        endpoints.append(float(local[idx+6]) if strength[idx] > 9 else None)
    long_axis = unit([slope,1.])
    normal = np.array([long_axis[1],-long_axis[0]])
    shift = offsets.mean()*normal[0]*normal*SCALE
    if dims[0] < .12:
        if None in endpoints:
            return None
        length = (endpoints[1]-endpoints[0])*math.hypot(1,slope)
        if abs(length*SCALE - dims[0]*1000) > 15:
            return None
        shift = np.array([offsets.mean()+slope*np.mean(endpoints),np.mean(endpoints)])*SCALE
    return dict(shift=shift,slope=slope,width=span*SCALE,end=endpoints[1])


def local_edges(image,joints,side,top,dims):
    eye = Wrist((image,joints),side)
    evidence = []
    for z in (top-.003,top,top+.003):
        view = eye.view(z,wide=True)
        pair = edge_pair(view,dims)
        if pair is None:
            continue
        normal = unit(eye.right-pair["slope"]*eye.down)
        dx,dy = pair["shift"]
        delta = dx*eye.right + dy*eye.down
        yaw = angle_deg(eye.right,normal)
        evidence.append([*delta,yaw,pair["width"],pair["end"]])
    if len(evidence)<2:
        return dict(action="observe",reason="weak_edge_pair",planes=len(evidence))
    values = np.array(evidence,float)
    if np.ptp(values[:,:3],axis=0).max()>3:
        return dict(action="observe",reason="unstable_edge_pair",planes=len(evidence))
    dx,dy,yaw,width = np.median(values[:,:4],axis=0)
    ends = values[np.isfinite(values[:,4]),4]*SCALE
    end_mm = float(np.median(ends)) if len(ends)>=2 and np.ptp(ends)<5 else None
    theta = math.radians(yaw)
    axis = math.cos(theta)*eye.right + math.sin(theta)*np.array([-eye.right[1],eye.right[0]])
    return dict(action="measured",source=dict(center=eye.tcp.tolist(),axis=eye.right.tolist()),
                target=dict(center=(eye.tcp+np.array([dx,dy,0.])/1000).tolist(),axis=axis.tolist()),
                valid_planes=len(evidence),width_mm=width,transverse_only=dims[0]>.12,
                view="gradient",end_mm=end_mm)


def head_review(head, depth, joints, sides, top, kind):
    dims = DIMS[kind]
    tcp = np.array([fk_from_joints(joints,side) for side in sides])
    center = tcp.mean(axis=0)[:2]
    result = dict(tcp_pixels=head_pixels(tcp).tolist())
    if len(sides)==2:
        direction = unit(tcp[0,:2]-tcp[1,:2])
        # Between the fingers there is usually an unoccluded central strip.
        # Estimate its height from this depth frame, independent of wrist calibration.
        camera = depth_geometry(depth)
        height = camera.origin[2]+camera.rays[:,:,2]*depth
        valid = (depth>0) & (np.abs(height-top*1000)<9)
        xy = camera.origin[:2]+camera.rays[valid,:2]*depth[valid,None]
        delta = xy-center*1000
        middle = ((np.abs(delta@direction)<dims[0]*120) &
                  (np.abs(delta@[direction[1],-direction[0]])<dims[1]*1200))
        if middle.sum()<60:
            return dict(result,reason="no_depth")
        head_top = float(np.median(height[valid][middle]))/1000
        result["plane_m"] = head_top
        guess = dict(center=center,axis=direction,support_z=head_top-dims[2])
        surface = board_surface(depth,guess,dims)
        result.update(surface=surface, search=footprint(center,direction,dims,top))
        if surface["status"] != "surface":
            return dict(result,reason=surface["status"])
        xy, axis = surface["center"][:2], surface["axis"]
    else:
        geometry = depth_geometry(depth)
        z = geometry.origin[2]+geometry.rays[:,:,2]*depth
        valid = (abs(z-top*1000)<9) & (depth>0)
        xy = geometry.origin[:2]+geometry.rays[valid,:2]*depth[valid,None]
        local = xy[np.linalg.norm(xy-center*1000,axis=1)<dims[0]*1500]
        result.update(points=len(local))
        if len(local)<35:
            return dict(result,reason="no_depth")
        xy = np.median(local,axis=0)/1000
        if np.linalg.norm(np.ptp(local,axis=0)) > np.linalg.norm(dims[:2])*1300:
            return dict(result,reason="ambiguous_depth")
        axis = fk(int(sides[0]=="right"),[joints[f"{sides[0]}_arm_joint{i}"]
                                         for i in range(1,7)])[1][:2,1]
        axis = unit([axis[1],-axis[0]])
    color = cv2.imdecode(np.frombuffer(head,np.uint8),1)
    if color is None or color.shape != (720,1280,3):
        return dict(result,reason="missing_head")
    polygon = footprint(xy,axis,dims,top)
    x,y,w,h = cv2.boundingRect(np.float32(polygon))
    if x<0 or y<0 or x+w>1280 or y+h>720:
        return dict(result,reason="outside_head")
    local = color[y:y+h,x:x+w].astype(np.float32)
    mask = np.zeros((h,w),np.uint8)
    cv2.fillConvexPoly(mask,np.int32(polygon)-np.int32([x,y]),1)
    wood = (local[:,:,2]-local[:,:,0]>16)&(local[:,:,2]>65)
    ratio = float(wood[mask!=0].mean())
    result.update(polygon=polygon,xy=list(xy),wood_fraction=ratio)
    if ratio < (.45 if len(sides)==2 else .25):
        return dict(result,reason="occlusion")
    return result


def fk_from_joints(joints,side):
    return fk(int(side=="right"),[joints[f"{side}_arm_joint{i}"] for i in range(1,7)])[0]


def check_stations(measured, surface, dims):
    """Test both projected grasp stations and the visible end, not absolute camera bias."""
    along = unit(surface["axis"])
    across = np.array([along[1],-along[0]])
    gaps, lateral, differences, end_errors = [],[],[],[]
    for side, sign in (("left",1),("right",-1)):
        hand = measured[side]
        delta = np.subtract(hand["target"]["center"][:2],surface["center"][:2])*1000
        station = sign*float(delta@along)
        gap = dims[0]*500 - station
        gaps.append(gap)
        lateral.append(float(delta@across))
        differences.append(abs(angle_deg(across,hand["target"]["axis"])))
        if hand.get("end_mm") is not None:
            end_errors.append(abs(hand["end_mm"]-gap))
    audit = dict(end_gap_mm=gaps, lateral_mm=lateral, yaw_difference_deg=differences,
                 observed_end_errors_mm=end_errors)
    if min(gaps)<dims[1]*.30*1000 or max(gaps)>dims[0]*.4*1000:
        return dict(audit,reason="outside_grasp_area")
    if max(differences)>7 or np.ptp(lateral)>dims[1]*250 or max(map(abs,lateral))>dims[1]*750:
        return dict(audit,reason="wrist_conflict")
    if not end_errors or max(end_errors)>dims[1]*.25*1000:
        return dict(audit,reason="end_conflict")
    return audit


def extra_edges(raw,joints,side,top,dims):
    image = cv2.imdecode(np.frombuffer(raw,np.uint8),1)
    if image is None:
        return dict(action="observe",reason="missing_wrist")
    try:
        return local_edges(image,joints,side,top,dims)
    except ValueError:
        return dict(action="observe",reason="unprojectable")


def fuse(measurements, head, extras, sides, kind):
    """Fall back only on unresolved cases. Keep original wrist results on any conflict."""
    dims = DIMS[kind]
    if head.get("reason"):
        return dict(reason=head["reason"],head=head)
    revised = {}
    for side in sides:
        old = measurements[side]
        extra = extras[side]
        if old["action"]=="measured":
            revised[side] = dict(old)
            if extra.get("action")=="measured":
                distance = np.linalg.norm(np.subtract(old["target"]["center"],extra["target"]["center"]))
                yaw = angle_deg(old["target"]["axis"],extra["target"]["axis"])
                if distance>.005 or abs(yaw)>5:
                    return dict(reason="local_conflict",head=head)
                revised[side]["end_mm"] = extra.get("end_mm")
        elif extra.get("action")=="measured":
            revised[side] = dict(extra,pixel_cue=old.get("pixel_cue"))
        else:
            return dict(reason=extra["reason"],head=head,side=side)
    if len(sides)==2:
        agreement=check_stations(revised,head["surface"],dims)
    else:
        pose=revised[sides[0]]
        shift=np.subtract(head["xy"],pose["target"]["center"][:2])*1000
        across=unit(pose["target"]["axis"])
        along=np.array([-across[1],across[0]])
        agreement=dict(across_mm=float(shift@across),along_mm=float(shift@along))
        if (abs(agreement["across_mm"])>dims[1]*500 or abs(agreement["along_mm"])>dims[0]*500
                or pose["transverse_only"]):
            agreement["reason"]="post_conflict"
    report=dict(head=head,agreement=agreement,measurements=revised)
    if agreement.get("reason"):
        return dict(report,reason=agreement["reason"])
    report["review"]=grasp_review(revised,dims,station_confirmed=True)
    return report


def opposite_wrist(raw, joints, side, xy, top, dims):
    """A passive wrist is often looking elsewhere. Associate by projection, not colour alone."""
    frame = cv2.imdecode(np.frombuffer(raw,np.uint8),1)
    if frame is None:
        return dict(status="unavailable")
    camera = Wrist((frame,joints),side)
    # A circle enclosing the part avoids guessing its yaw from a partial top.
    radius = np.linalg.norm(dims[:2])/2
    angle = np.arange(24)*math.pi/12
    ring = xy + np.column_stack([np.cos(angle),np.sin(angle)])*radius
    try:
        polygon = camera.project(ring,top)
    except ValueError:
        return dict(status="outside")
    box = polygon.tolist()
    if (polygon.min(0)<0).any() or (polygon.max(0)>[639,479]).any():
        return dict(status="clipped",polygon=box)
    mask = np.zeros(frame.shape[:2],np.uint8)
    cv2.fillConvexPoly(mask,np.int32(polygon),1)
    rgb = frame[mask!=0].astype(float)
    if len(rgb)<500:
        return dict(status="small",polygon=box)
    fraction = float(np.mean((rgb[:,2]-rgb[:,0]>16)&(rgb[:,2]>65)))
    return dict(status="possible" if fraction>.18 else "occluded",polygon=box,
                wood_fraction=fraction)


def recover(selected, frames, depth, joints, sides, top, kind, worker=None, *, retain_edges=False):
    """Evaluate only a single capture bundle. Return candidates, never a closure permit."""
    if kind not in ("post","long","short") or depth is None or not frames.get("head"):
        return dict(reason="unsupported_view")
    if kind=="post" and sides not in (("left",),("right",)):
        return dict(reason="arm_unknown")
    if kind!="post" and tuple(sides)!=("left","right"):
        return dict(reason="wrist_missing")
    if any(not frames.get(s) for s in sides):
        return dict(reason="wrist_missing")
    jobs = {s:(extra_edges,(frames[s],joints,s,top,DIMS[kind])) for s in sides}
    if worker:
        futures = {s:worker.pool.submit(fn,*args) for s,(fn,args) in jobs.items()}
    head = head_review(frames["head"],depth,joints,sides,top,kind)
    if kind=="post":
        other = "left" if sides[0]=="right" else "right"
        xy = head.get("xy",fk_from_joints(joints,sides[0])[:2])
        if other in frames:
            head["passive"] = opposite_wrist(frames[other],joints,other,xy,top,DIMS[kind])
    if worker:
        extras = {s:f.result() for s,f in futures.items()}
    else:
        extras = {s:fn(*args) for s,(fn,args) in jobs.items()}
    report = fuse(selected,head,extras,sides,kind)
    if retain_edges:
        report["registration_edges"] = extras
    return report
