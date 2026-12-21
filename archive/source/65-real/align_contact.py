"""Pre-close rectangular grasp screening. Distances on the wrist image are projections.
A screen can veto closure but cannot certify contact, load sharing or grasp success.
"""
import math

import cv2
import numpy as np

from robot import fk


def end_line(image, x0, x1, jaw_y, reach):
    """Fit the exposed board end from independent chroma and luminance transitions."""
    height = image.shape[0]
    columns = np.rint(np.linspace(x0, x1, 23)).astype(int)
    top = max(0, int(jaw_y - .12 * height))
    stop = height - 6
    pixels = image[top:stop, columns].astype(np.float32)
    chroma = cv2.GaussianBlur(pixels[:,:,2]-pixels[:,:,0],(3,9),1.8)
    light = cv2.GaussianBlur(pixels.mean(axis=2),(3,9),1.8)
    start, finish = round(jaw_y)-top, math.ceil(jaw_y+reach)-top
    covered = (chroma[start:finish]>12) & (light[start:finish]>60)
    # A near end outside the sampling region need not be extrapolated. Require
    # continuous wood colour at both edges, not just a bright patch at centre.
    if (len(covered)==finish-start and covered.size and
            min(covered[:,:4].mean(),covered[:,-4:].mean())>.9 and
            np.min(covered.mean(axis=1))>.75):
        return dict(lower_bound=jaw_y+reach)
    # An end is a sustained loss of wood colour, not a dark knot within the board.
    fall = chroma[:-14]-chroma[14:]
    contrast = np.abs(light[:-14]-light[14:])
    scores = np.where((fall>7) & (chroma[:-14]>12),fall+.12*contrast,0)
    peak = np.argmax(scores,axis=0)
    valid = scores.max(axis=0)>0
    x = columns[valid].astype(float)
    y = peak[valid]+top+7.
    if len(x)<10 or np.ptp(x)<.65*(x1-x0):
        return None
    dx = x[:,None]-x
    span = dx>.35*(x1-x0)
    slope = np.median((y[:,None]-y)[span]/dx[span])
    offset = np.median(y-slope*x)
    inliers = abs(y-slope*x-offset) <= 5
    if inliers.sum()<10 or np.ptp(x[inliers])<.65*(x1-x0):
        # Far ends can be curved by lens distortion or broken up by wood knots.
        # A visible lower bound is sufficient only when it clears both strips.
        return dict(lower_bound=float(y.min())) if len(y)>=18 else None
    slope,offset = np.polyfit(x[inliers],y[inliers],1)
    if abs(slope)>.45:
        return None
    return dict(slope=float(slope),offset=float(offset),count=int(inliers.sum()))


def pad_window(edge_x, sign, edge_slope, y, reach, band):
    # The inner strip follows the corresponding visible object edge.
    return np.float32([[edge_x+edge_slope*t+sign*w,y+t]
                       for t,w in [(0,0),(0,band),(reach,band),(reach,0)]])


def capture_screen(image, joints, side, dims, cue):
    """Use the weaker of two image strips, plus the measured closing-axis inclination.
    The reference strip spans one thickness, capped at one third of visible width.
    """
    if not cue or side not in ("left","right"):
        return dict(status="unknown",reason="no_edges")
    left,right,y = cue["jaws"]
    polygon = np.asarray(cue["polygon"],float)
    if polygon.shape!=(4,2) or not np.isfinite([left,right,y,*polygon.ravel()]).all():
        return dict(status="unknown",reason="invalid_edges")
    delta_y = polygon[2,1]-polygon[1,1]
    if delta_y<32:
        return dict(status="unknown",reason="short_edge_tracks")
    slopes = (polygon[[3,2],0]-polygon[[0,1],0])/delta_y
    borders = polygon[[3,2],0]+slopes*(y-polygon[2,1])
    width_px = float(borders[1]-borders[0])
    if width_px<40 or borders[0]<0 or borders[1]>=image.shape[1] or right<=left:
        return dict(status="unknown",reason="invalid_width")
    width,thickness = np.array(dims[1:])*1000
    reach = width_px*min(thickness/width,1/3)
    band = reach/2
    fit = end_line(image,borders[0]+.1*width_px,borders[1]-.1*width_px,y,reach)
    if fit is None:
        return dict(status="unknown",reason="end_unseen")
    bounded = "lower_bound" in fit
    if bounded:
        if fit["lower_bound"] < y+reach:
            return dict(status="unknown",reason="end_unseen")
        slope,offset,count = 0.,fit["lower_bound"],0
    else:
        slope,offset,count = fit["slope"],fit["offset"],fit["count"]
    q = [joints[f"{side}_arm_joint{k}"] for k in range(1,7)]
    if not np.isfinite(q).all():
        return dict(status="unknown",reason="invalid_joints")
    _,rotation = fk(int(side=="right"),q)
    vertical = abs(rotation[2,1])
    level_difference = width*vertical/max(math.hypot(*rotation[:2,1]),1e-6)
    # Clip each projected strip by the board end and the visible jaw opening.
    opening = np.float32([[left,0],[right,0],[right,slope*right+offset],[left,slope*left+offset]])
    pads = []
    for idx,sign in enumerate((1,-1)):
        rectangle = pad_window(borders[idx],sign,slopes[idx],y,reach,band)
        area,clipped = cv2.intersectConvexConvex(rectangle,opening)
        depth = slope*borders[idx]+offset-y
        pads.append(dict(depth_px=float(depth),window=rectangle.tolist(),
                         usable=clipped.reshape(-1,2).tolist() if area>0 else [],
                         coverage=float(np.clip(area/(reach*band),0,1))))
    weaker = min(p["coverage"] for p in pads)
    # Development thresholds, evaluated on archived images; never a release gate.
    depth = min(p["depth_px"] for p in pads)
    if not bounded and depth < reach and weaker<1/3:
        reason = "short_capture"
    elif not bounded and depth < reach and weaker<.75 and level_difference>thickness:
        reason = "short_and_tilted"
    else:
        reason = None
    return dict(status="adjust" if reason else "no_veto",reason=reason,
                depth_px=depth,coverage=weaker,lower_bound=bounded,
                projected_height_difference_mm=float(level_difference),
                thickness_mm=float(thickness),edge_inliers=count,pads=pads,
                end=[[float(x),slope*x+offset] for x in borders],
                jaws=[left,right,y],window_px=float(reach))


def contact_veto(measurements):
    """Keep both sides' findings. An unsupported side never becomes an automatic pass."""
    details = {s:m.get("contact",dict(status="unknown")) for s,m in measurements.items()}
    flagged = [s for s,record in details.items() if record["status"]=="adjust"]
    return dict(adjust=flagged, arms=details)
