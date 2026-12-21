"""EX001 observation adapters. Wrist inputs are BGR and native, unwarped SDK images."""
import math

import cv2
import numpy as np

from align import Align, unit
from align_contact import capture_screen
from robot import CAL, DIMS, fk, solve
from sdk_observation import align as register_depth
from vision import find_top, cloud
from tower_perception import Wrist, SCALE, inspect_grasp
from tower_offline import relative_goal, seat_evidence
from tower_signals import parts_at, wood_alignment, roof_view, thin_cap


def edges(view, width_mm, green):
    """Fit the two visible sides on a rectified wrist plane, ignoring internal wood grain."""
    b, g, r = cv2.split(view.astype(np.float32))
    if green:
        return fit_strip((g > r*1.2) & (g > b*1.05) & (g > 24), width_mm)
    chroma = r-b
    bright = (r > 65) & (g > 50)
    for threshold in (12, 16, 20, 24):
        result = fit_strip((chroma > threshold) & bright, width_mm)
        if result is not None:
            return result
    return None


def fit_strip(visible, width_mm):
    mask = cv2.morphologyEx(visible.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5,5), np.uint8))
    _, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    cx, cy = (np.array(mask.shape[1::-1])-1)//2
    index = labels[cy,cx]
    if not index or stats[index,-1] < 400:
        return None
    region = labels == index
    lo = region.argmax(1)
    hi = region.shape[1]-1 - region[:,::-1].argmax(1)
    width = (hi-lo+1)*SCALE
    valid = (lo > 4) & (hi < 2*cx-4) & (abs(width-width_mm) < max(8, width_mm*.24))
    y = np.flatnonzero(valid)
    if len(y) < 25:
        return None
    lines = np.column_stack((lo,hi))[valid] - cx
    rows = y - cy
    model = np.column_stack((rows,np.ones(len(rows))))
    # Sparse edge outliers should not drag the initial estimate away from the centre.
    interval = len(rows)//2
    slopes = np.median((lines[interval:]-lines[:-interval]) /
                       (rows[interval:]-rows[:-interval])[:,None],axis=0)
    offsets = np.median(lines - rows[:,None]*slopes,axis=0)
    keep = np.max(abs(rows[:,None]*slopes+offsets-lines),axis=1) < 5
    if keep.sum() < 20 or rows[keep].min() > 10 or rows[keep].max() < -10:
        return None
    slopes, offsets = np.linalg.lstsq(model[keep], lines[keep], rcond=None)[0]
    if abs(np.diff(np.arctan(slopes))[0]) > math.radians(7):
        return None
    slope = float(slopes.mean())
    normal = unit([1., -slope])
    transverse = offsets.mean()*SCALE*normal[0]
    # A long slab can leave the field of view. Only infer the longitudinal centre
    # when both ends are visible. Otherwise the task must verify its grasp station.
    yy, xx = np.nonzero(region)
    inside = abs((xx-cx) - slope*(yy-cy) - offsets.mean()) < width_mm*.52/SCALE
    xx, yy = xx[inside], yy[inside]
    if len(xx) < 100:
        return None
    along = ((xx-cx)*-normal[1] + (yy-cy)*normal[0]) * SCALE
    ends = np.percentile(along, [1,99])
    clipped = yy.min() < 3 or yy.max() > 2*cy-3
    return transverse, slope, float(np.diff(offsets)[0]*SCALE*normal[0]), ends, clipped


def wrist_measure(image, joints, side, plane_m, dims, green=False, wide=False):
    eye = Wrist((image, joints), side)
    if not wide and not green and dims[0] < .12:
        full = inspect_grasp((image,joints,plane_m),side,dims)
        if "offset" in full:
            x, y = full["offset"]
            shift = x*eye.right + y*eye.down
            angle = math.radians(full["angle"])
            normal = math.cos(angle)*eye.right + math.sin(angle)*eye.down
            return dict(action="measured", source=dict(center=eye.tcp.tolist(),axis=eye.right.tolist()),
                        target=dict(center=(eye.tcp+np.r_[shift/1000,0.]).tolist(),axis=normal.tolist()),
                        valid_planes=full["valid_planes"], transverse_only=False, width_mm=None)
    records = []
    for z in (plane_m-.003, plane_m, plane_m+.003):
        result = edges(eye.view(z,wide=wide), 1000*dims[1], green)
        if result is None:
            continue
        across, slope, width, ends, clipped = result
        along = unit(eye.down + slope*eye.right)
        normal = unit(eye.right - slope*eye.down)
        full = not clipped and abs(np.ptp(ends)-1000*dims[0]) < 15
        offset = across * normal + (ends.mean()*along if full else 0)
        yaw = math.degrees(math.atan2(eye.right[0]*normal[1]-eye.right[1]*normal[0],
                                     eye.right@normal))
        records.append((*offset, yaw, width, full))
    if len(records) < 2:
        return dict(action="observe", reason="edges_missing", valid_planes=len(records))
    values = np.array(records)
    if np.ptp(values[:,:3],axis=0).max() > 3 or np.ptp(values[:,4]) > 0:
        return dict(action="observe", reason="plane_disagreement", valid_planes=len(records))
    dx,dy,yaw,width,full = np.median(values,axis=0)
    origin = dict(center=eye.tcp.tolist(), axis=eye.right.tolist())
    turn = math.radians(yaw)
    axis = math.cos(turn)*eye.right + math.sin(turn)*np.array([-eye.right[1],eye.right[0]])
    goal = dict(center=(eye.tcp + np.array([dx,dy,0.])/1000).tolist(), axis=axis.tolist())
    return dict(action="measured", source=origin, target=goal, valid_planes=len(records),
                width_mm=float(width), transverse_only=not bool(full))


def grasp_limits(dims):
    return Align(min(5., dims[1]*.08*1000), 5.)


def grasp_review(measurements, dims, station_confirmed=False):
    report = {}
    for side, measurement in measurements.items():
        if measurement["action"] != "measured":
            return dict(action="observe", reason=measurement["reason"], side=side)
        review = grasp_limits(dims).evaluate(measurement["source"], measurement["target"])
        if measurement["transverse_only"] and not station_confirmed and review["action"]=="aligned":
            review.update(action="observe", reason="along_axis_unknown")
        report[side] = review
    for action in ("observe","replan","align"):
        if any(r["action"] == action for r in report.values()):
            return dict(action=action, arms=report)
    return dict(action="aligned" if report else "observe", arms=report)


def grasp_candidate(measurements, report, dims, q):
    """Empty hands may align independently. Both arms are checked again before closing."""
    start = np.array(q,float).reshape(2,6)
    end = start.copy()
    for name, review in report["arms"].items():
        if review["action"] != "align":
            continue
        side = ("left","right").index(name)
        pose = measurements[name]
        candidate = grasp_limits(dims).candidate(start,pose["source"],pose["target"],(side,),fk,solve)
        end[side] = candidate["end"][side]
    return dict(start=start.tolist(),end=end.tolist(),needs_path_check=True)


def seat_offset(review):
    """Fuse the two signed across-support measurements only when they agree."""
    result = seat_evidence(review)
    if result in ("observe", "rotate"):
        return dict(action=result)
    a,b = review["direct"],review["wrist"]
    if result == "recenter" and a*b <= 0:
        return dict(action="observe")
    across = (a+b)/2
    measured = dict(center=[across*.001,0.])
    target = dict(center=[0.,0.])
    report = Align(review["board_size"][1]/4, 12., axes=("x",)).evaluate(measured,target)
    return dict(report, action="align" if result == "recenter" else report["action"],
                frame="support_normal", yaw_abs_deg=review["yaw"])


def profile(part):
    return {"base_board":"long", "upper_board":"short", "cap":"cap", "roof":"roof"}.get(part,"post")


def image_measure(raw, positions, side, plane, kind):
    image = cv2.imdecode(np.frombuffer(raw,np.uint8),cv2.IMREAD_COLOR)
    if image is None:
        return dict(action="observe",reason="decode_failed")
    return grasp_image(image, positions, side, plane, kind)


def grasp_image(image, positions, side, plane, kind):
    result = wrist_measure(image,positions,side,plane,DIMS[kind],kind=="roof")
    result["view"] = "local"
    if result["action"] == "observe" or (result.get("transverse_only") and DIMS[kind][0] < .12):
        try:
            wide = wrist_measure(image,positions,side,plane,DIMS[kind],kind=="roof",wide=True)
        except ValueError:
            wide = dict(action="observe",reason="wide_out_of_view")
        if wide["action"]=="measured" and (result["action"]=="observe" or not wide["transverse_only"]):
            result = dict(wide,view="wide")
        else:
            result["wide_review"] = wide.get("reason","partial")
    result["pixel_cue"] = (roof_view(image) if kind=="roof"
                           else wood_alignment(image, kind in ("long","short")))
    if kind in ("post", "long", "short", "cap"):
        result["contact"] = capture_screen(image,positions,side,DIMS[kind],result["pixel_cue"])
    return result


def placement_goal(skill, observed):
    part = observed[skill.part]
    if skill.relation == "stage" or "table" in skill.supports:
        return part.get("goal")
    if not all(observed.get(k, {}).get("placed") is True for k in skill.supports):
        return None
    first, span = None, None
    if skill.part.endswith("_middle"):
        span = observed.get("upper_board", {}).get("post_span")
        if not span:
            return None
        other = "left_middle" if skill.part == "right_middle" else "right_middle"
        if observed.get(other, {}).get("placed"):
            first = other
    return relative_goal(skill, observed, span, first)


def measured_top(depth, kind, goal, top_m, head=None):
    """Require a unique visible rectangle at the supplied object height."""
    if top_m is None or not np.isfinite(top_m):
        return None
    if kind == "roof":
        if head is None:
            return None
        image = cv2.imdecode(np.frombuffer(head,np.uint8),cv2.IMREAD_COLOR)
        if image is None:
            return None
        intr = dict(di=[CAL["depth_K"], []], ci=[CAL["head_K"],CAL["head_D"]])
        rgb,plane = register_depth(image[:,:,::-1].copy(),depth,dict(depth=CAL["depth"],intr=intr))
        roofs = find_top(cloud(plane),rgb,kind,top_m-DIMS[kind][2])
        if len(roofs) != 1 or np.linalg.norm(roofs[0]["xy"]-goal["center"][:2]) > .055:
            return None
        return dict(center=[*roofs[0]["xy"],top_m],axis=roofs[0]["axis"].tolist(),axis_type="ridge")
    if kind == "cap":
        base = dict(center=np.array(goal["center"][:2])*1000,height=(top_m-DIMS[kind][2])*1000)
        patch = thin_cap(depth,base)
        if patch is not None:
            return dict(center=[*(np.array(patch["center"])/1000),top_m],axis=patch["axis"])
        return None
    candidates = []
    for patch in parts_at(depth, kind, top_m*1000):
        xy = np.array(patch["center"])/1000
        size = np.array(patch["extent"])
        if (np.linalg.norm(xy-goal["center"][:2]) < .055
                and np.all(abs(size-1000*np.array(DIMS[kind][:2])) < 12)
                and size[0] > 1.15*size[1]):
            candidates.append(dict(center=[*xy,patch["height"]/1000],axis=patch["axis"]))
    return candidates[0] if len(candidates) == 1 else None


def place_review(skill, observed, facts, depth, phase):
    goal = placement_goal(skill, observed)
    if goal is None:
        return dict(action="observe",reason="missing_goal")
    kind = profile(skill.part)
    dims = DIMS[kind]
    top = (facts.get("held_top_m") if phase == "transfer"
           else goal["support_z"] + dims[2])
    surface = facts.get("measured_pose")
    if surface is None and depth is not None:
        surface = measured_top(depth,kind,goal,top,facts.get("head_image"))
    if not surface:
        return dict(action="observe",reason="missing_object_pose")
    # A triangular roof requires its ridge axis. The enclosing rectangle is ambiguous.
    if kind == "roof" and surface.get("axis_type") != "ridge":
        return dict(action="observe",reason="ridge_unseen")
    rule = Align(min(8.,dims[1]*150), 6.)
    report = rule.evaluate(surface,goal)
    if report["action"] == "align" and phase == "transfer":
        if facts.get("unloaded_clear") is not True or facts.get("side") not in ("left","right"):
            return dict(report,action="replan",reason="clearance_or_arm_unknown")
        side = int(facts["side"] == "right")
        try:
            report["proposal"] = rule.candidate(facts["q"],surface,goal,(side,),fk,solve)
        except ValueError as exc:
            return dict(report,action="replan",reason=str(exc))
    return report
