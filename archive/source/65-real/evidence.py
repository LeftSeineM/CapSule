"""Check sensor evidence at handoffs. These checks can veto, never issue a command."""
import numpy as np
from robot import CAL, fk, LIMIT
from vision import cloud,find_top


class Hold(RuntimeError):
    """The active intent must be discarded and the scene observed again."""


def validate_packet(packet,previous=None):
    for key in ("head","left","right"):
        frame=packet[key]
        if frame.dtype!=np.uint8 or frame.ndim!=3 or frame.shape[-1]!=3 or frame[::8,::8].std()<3:
            raise Hold("invalid camera "+key)
    depth=packet["depth"]
    if depth.dtype!=np.uint16 or depth.shape!=(360,640) or np.count_nonzero(depth)<5000:
        raise Hold("insufficient head depth")
    q,g=np.asarray(packet["q"]),np.asarray(packet["grip"])
    if q.shape!=(2,6) or g.shape!=(2,) or not np.isfinite(q).all() or not np.isfinite(g).all():
        raise Hold("invalid encoders")
    if np.any(q<LIMIT[0]-.01) or np.any(q>LIMIT[1]+.01):
        raise Hold("joint reading outside calibration")
    if previous is not None:
        if any(not float(packet[key])>float(previous[key]) for key in ("seq","stamp","published")):
            raise Hold("stale sensor packet")


def camera_above(q,arms):
    heights=[]
    for side in arms:
        _,orientation=fk(side,np.asarray(q[side]))
        radial=np.asarray(CAL["wrist"][side]["T"]).reshape(4,4)[:3,3].copy()
        radial[0]=0
        heights.append(float((orientation@radial)[2]))
    if not heights or not np.isfinite(heights).all() or min(heights)<=0:
        raise Hold("wrist camera below grip axis")
    return heights


def grip_check(g,kind,arms,close_reference=None):
    # Provisional envelopes for the printed set and G fingers. They screen out
    # empty grasps but cannot alone prove that the intended object is held.
    bounds={"long":(.40,.66),"short":(.40,.66),"post":(.24,.46),
            "cap":(.31,.49),"roof":(.28,.46)}
    low,high=bounds[kind]
    arms=list(arms)
    board=kind in ("long","short")
    if (board and sorted(arms)!=[0,1]) or (not board and len(arms)!=1):
        raise Hold("wrong number of holding arms")
    actual=np.asarray(g,dtype=float)[arms]
    if not np.isfinite(actual).all() or np.any(actual<low) or np.any(actual>high):
        raise Hold("unexpected grip width")
    if board and np.ptp(actual)>.085:
        raise Hold("board aperture disagreement")
    if close_reference is not None:
        initial=np.asarray(close_reference,dtype=float)[arms]
        if not np.isfinite(initial).all() or np.max(np.abs(initial-actual))>.045:
            raise Hold("grip drift since closure")


def choices_match(old,current):
    if len(old)!=len(current) or not old:
        return False
    for a,b in zip(old,current):
        if a["kind"]!=b["kind"] or not np.linalg.norm(a["xy"]-b["xy"])<.005:
            return False
        if not abs(a["top"]-b["top"])<.004:
            return False
        if not abs(np.dot(a["axis"],b["axis"]))>=np.cos(np.deg2rad(10)):
            return False
    return True


def roof_check(packet,goal):
    points=cloud(packet["depth"])
    visible=find_top(points,packet["head"],"roof",goal[2])
    candidates=[o for o in visible if np.linalg.norm(o["xy"]-goal[:2])<.08]
    if len(candidates)!=1:
        raise Hold("roof not uniquely visible before release")
    delta=goal[:2]-candidates[0]["xy"]
    if not np.linalg.norm(delta)<.014:
        raise Hold(f"recenter roof before release: {(delta*1000).round(1)} mm")
    return delta
