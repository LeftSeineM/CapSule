"""Sensor-only client. No simulator package, layout, object IDs or simulator state."""
import json
import time
import sys
from pathlib import Path
import numpy as np
from robot import plan,LOOK,HOME,DIMS,fk,solve
from scipy.interpolate import CubicSpline
from scipy.spatial.transform import Rotation, Slerp
from vision import scan,find_top,cloud,table
from evidence import Hold, camera_above, choices_match, grip_check, validate_packet, roof_check

def plain(x):
    if isinstance(x,np.ndarray):
        return x.tolist()
    if isinstance(x,np.generic):
        return x.item()
    raise TypeError(type(x).__name__)


def event(name,**info):
    row=json.dumps(dict(event=name,**info),default=plain)
    print(row[:350],flush=True)
    with open("events.jsonl","a") as f:
        print(row,file=f)


class Link:
    def __init__(self):
        self.sequence=0
        self.frame=-1
        self.image=self.sense()
        self.q=self.image["q"]
        self.g=self.image["grip"]

    def sense(self,n=1):
        last=time.monotonic()
        while True:
            if Path("sensor.npz").exists():
                with np.load("sensor.npz",allow_pickle=False) as packet:
                    assert set(packet.files)=={"head","depth","left","right","q","grip","stamp","published","completed","seq"}
                    if int(packet["completed"])==self.sequence and int(packet["seq"])>=self.frame+n:
                        image={k:packet[k] for k in packet.files}
                        validate_packet(image,getattr(self,"image",None))
                        self.frame=int(image["seq"])
                        self.image=image
                        return image
            if time.monotonic()-last>180:
                raise TimeoutError("missing observation")
            time.sleep(.04)

    def move(self,phase,targets,speed=1.45,paired=False):
        samples=[]
        for q,g,minimum in targets:
            q,g=np.asarray(q),np.asarray(g)
            duration=max(.10,minimum,1.6*np.max(np.abs(q-self.q))/speed,1.6*np.max(np.abs(g-self.g))/1.08)
            u=np.linspace(0,1,int(np.ceil(duration/.02))+1)[1:,None]
            w=u*u*(3-2*u)
            a=np.r_[self.q.ravel(),self.g]
            b=np.r_[q.ravel(),g]
            if paired and phase in ("lift","carry","place"):
                # Endpoint-only joint interpolation squeezes the held plank.
                # Keep forearm spacing along the entire Cartesian path.
                samples.extend(paired_trajectory(self.q,q,g,w[:,0]))
            else:
                samples.extend(a+(b-a)*w)
            self.q,self.g=q,g
        samples.extend([samples[-1]]*12)
        self.sequence+=1
        np.savez("next.npz",commands=np.asarray(samples),phase=phase,sequence=self.sequence)
        Path("next.npz").replace("request.npz")
        data=self.sense(2)
        error=np.max(abs(data["q"]-self.q))
        event(phase,step=self.sequence,stamp=data["stamp"],error=error,grip=data["grip"])
        if error>.06:
            raise RuntimeError(f"joint tracking {error:.3f}")
        return data

    def save(self,label):
        np.savez_compressed("obs_"+label+".npz",**self.image)


def paired_trajectory(start,end,grip,fractions):
    poses=[(fk(i,start[i]),fk(i,end[i])) for i in range(2)]
    length=max(np.linalg.norm(a[0]-b[0]) for a,b in poses)
    ts=np.linspace(0,1,max(2,int(np.ceil(length/.012))+1))
    points=np.empty((len(ts),2,6))
    points[0],points[-1]=start,end
    for arm,((a,r0),(b,r1)) in enumerate(poses):
        turns=Slerp([0,1],Rotation.from_matrix([r0,r1]))
        for j,t in enumerate(ts[1:-1],1):
            points[j,arm]=solve(arm,a+t*(b-a),turns(t).as_matrix(),points[j-1,arm])
    samples=CubicSpline(ts,points,axis=0)(fractions)
    baseline=np.linalg.norm(poses[0][0][0]-poses[1][0][0])
    for qs in samples:
        tips=[fk(i,qs[i])[0] for i in range(2)]
        if abs(np.linalg.norm(tips[0]-tips[1])-baseline)>.0015 or abs(tips[0][2]-tips[1][2])>.0015:
            raise ValueError("board TCP disagreement")
    return np.column_stack((samples.reshape(-1,12),np.tile(grip,(len(samples),1))))


def transfer(link,obj,goal,angle=None):
    routes=plan(obj,goal,angle)
    kind=obj["kind"]
    event("plan",kind=kind,source=obj,goal=goal,arms=list(routes),
          tilt=[v["tilt"] for v in routes.values()])
    def q(i):
        pair=LOOK.copy()
        for side,data in routes.items():
            pair[side]=data["qs"][i]
        return pair
    opened=np.array([.68,.68])
    closed=opened.copy()
    for side in routes:
        closed[side]=dict(post=.208,long=.425,short=.425,roof=.265,cap=.30)[kind]
    tag=str(link.sequence)
    if getattr(link,"servo",False) and kind=="post":
        from servo import align
        link.move("approach",[(q(0),opened,1.5),(q(1),opened,.55)])
        obj,routes=align(link,obj,goal,angle,routes,opened,tag,event)
        link.move("descend",[(q(2),opened,.6)])
    else:
        link.move("approach",[(q(0),opened,1.5),(q(1),opened,.55),(q(2),opened,.6)])
    link.save(tag+"_contact")
    paired=len(routes)==2
    if paired:
        event("wrist_height",metres=camera_above(link.image["q"],routes))
    closed_reading=link.move("close",[(q(2),closed,.55)])
    grip_check(closed_reading["grip"],kind,routes)
    reference=closed_reading["grip"]
    held=link.move("lift",[(q(3),closed,.65)],paired=paired)
    link.save(tag+"_lift")
    gap=[float(held["grip"][i]-closed[i]) for i in routes]
    event("aperture",gap=gap)
    grip_check(held["grip"],kind,routes,reference)
    if min(gap)<.009:
        raise RuntimeError("no sustained closure resistance at test lift")
    arrived=link.move("carry",[(q(4),closed,1.15 if paired else .7)]+[(q(i),closed,.24) for i in range(5,13)],paired=paired)
    grip_check(arrived["grip"],kind,routes,reference)
    if any(arrived["grip"][i]-closed[i]<.009 for i in routes):
        link.save(tag+"_lost")
        raise RuntimeError("grip resistance lost during transfer")
    placed=link.move("place",[(q(13),closed,.75),(q(14),closed,.55)],paired=paired)
    link.save(tag+"_pre_release")
    grip_check(placed["grip"],kind,routes,reference)
    event("release_evidence",kind=kind,grip=placed["grip"])
    if kind=="roof" and goal[2]>link.table_z+.05:
        delta=roof_check(placed,goal)
        event("roof_check",offset_mm=delta*1000)
    link.move("release",[(q(14),opened,.6)])
    if any(link.image["grip"][i]<.60 for i in routes):
        raise Hold("opening not confirmed")
    link.move("withdraw",[(q(15),opened,.65),(q(16),opened,.65),(LOOK,opened,1.8)])
    link.save(tag+"_after")
    results=find_top(cloud(link.image["depth"]),link.image["head"],kind,goal[2])
    matches=[o for o in results if np.linalg.norm(o["xy"]-goal[:2])<.018]
    event("visual_check",matches=matches,observed=results)
    if len(matches)!=1:
        raise RuntimeError("placement not confirmed by depth")
    return matches[0]


def check_axis(obj,desired,stage):
    # Vision returns an unoriented line. A 180-degree flip is equivalent.
    axis=np.asarray(obj["axis"])
    error=float(np.rad2deg(np.arccos(np.clip(abs(axis@desired),0.,1.))))
    event("orientation",stage=stage,axis=axis,desired=desired,error_deg=error)
    if not np.isfinite(error) or error>10:
        raise RuntimeError(f"{stage} orientation not confirmed")


def main(mode):
    link=Link()
    link.servo=mode in ("wrist","both","bias_wrist")
    adaptive=mode in ("relative","both")
    intent=json.loads(Path("servo_intent.json").read_bytes()) if mode in ("base","wrist","relative","both","bias_base","bias_wrist") else None
    link.move("survey",[(LOOK,[.68,.68],1.4)])
    link.sense(2)
    link.save("survey")
    z,objs=scan(link.image)
    link.table_z=z
    event("scan",height=z,objects=objs)
    if sorted(o["kind"] for o in objs)!=sorted(["post"]*4+["cap","roof","short","long"]):
        raise RuntimeError("inventory incomplete")
    from concurrent.futures import ThreadPoolExecutor
    pool=ThreadPoolExecutor(max_workers=1)
    preview=None
    tx=.68
    installed=[]
    def get(kind,side=None):
        objects=find_top(cloud(link.image["depth"]),link.image["head"],kind,z)
        if kind=="post":
            choices=[o for o in objects if side*o["xy"][1]>0 and
                     all(np.linalg.norm(o["xy"]-center)>.035 for center in installed)]
            if not choices:
                raise RuntimeError("free post not visible")
            return min(choices,key=lambda o:o["xy"][0])
        if len(objects)!=1:
            raise RuntimeError("ambiguous source "+kind)
        return objects[0]
    for layer,board in enumerate(("long","short")):
        offset=.14 if layer==0 else .085
        support_z=z if layer==0 else top
        order=[-1,1]
        if intent:
            first=intent["upper" if layer else "bottom"]
            order=[1,-1] if first=="L" else [-1,1]
            event("sol_order",layer=layer,first=first)
        if mode.startswith("q4"):
            from q4 import select
            now=time.monotonic()
            pair=[get("post",1),get("post",-1)]
            can_use=preview is not None and choices_match(frozen,pair)
            choice=preview.result() if can_use else select(link.image,*pair,layer)
            # A fresh pair must still exist after the model has returned.
            link.sense()
            current=[get("post",1),get("post",-1)]
            if not choices_match(pair,current):
                event("discard",reason="post geometry changed during decision",layer=layer)
                choice=select(link.image,*current,layer)
                can_use=False
                link.sense()
                if not choices_match(current,[get("post",1),get("post",-1)]):
                    raise Hold("unstable post geometry after re-observation")
            order=choice['order']
            event("q4",**choice,wait=time.monotonic()-now,used_preview=can_use,layer=layer)
        placed=[]
        center=np.array([tx,0.])
        direction=np.array([0.,1.])
        if adaptive and layer:
            center=result["xy"].copy()
            direction=result["axis"].copy()
            if direction[1]<0:
                direction=-direction
        for sign in order:
            src=get("post",sign)
            if mode in ("bias_base","bias_wrist"):
                # Controlled error in the initial visual estimate, never in the physics.
                turn=Rotation.from_euler("z",5,degrees=True).as_matrix()[:2,:2]
                src=dict(src,xy=src["xy"]+np.array([.004,.005]),axis=turn@src["axis"])
                event("injected",translation_mm=[4,5],yaw_deg=5)
            target=center+offset*sign*direction
            if adaptive and placed:
                target=placed[0]["xy"]+2*offset*sign*direction
                if np.linalg.norm(target-center-offset*sign*direction)>.01:
                    raise Hold("post would accumulate excessive shift")
            event("next_target",layer=layer,xy=target,adaptive=adaptive)
            post=transfer(link,src,[*target,support_z],np.arctan2(-direction[0],direction[1]))
            placed.append(post)
            installed.append(post["xy"].copy())
            if mode in ("post","bias_base","bias_wrist"):
                return "first_post_verified"
        if adaptive:
            from servo import observe_pair
            placed=observe_pair(link,placed,support_z,offset,event)
        middle=np.mean([p["xy"] for p in placed],axis=0)
        line=(placed[1]["xy"]-placed[0]["xy"])
        yaw=np.arctan2(line[1],line[0])%np.pi
        src=get(board)
        if mode=="q4async" and layer==0:
            frozen=[get("post",1),get("post",-1)]
            preview=pool.submit(select,link.image,*frozen,1)
        result=transfer(link,src,[*middle,support_z+DIMS['post'][2]],yaw)
        tx=float(result["xy"][0])
        top=result["top"]
        if mode=="bridge":
            return "bridge_verified"
    # The visible triangular base and the cap run along the short bridge.
    # The optical ridge axis is perpendicular to that base.
    across=np.array(result["axis"])
    if across[1]<0:
        across=-across
    ridge=np.array([across[1],-across[0]])
    yaw=np.arctan2(across[1],across[0])
    cap=transfer(link,get("cap"),[*result["xy"],top],yaw)
    check_axis(cap,across,"cap")
    # Reorient on an observed empty patch before the final grip. The hand
    # cannot keep the original grasp at the requested orientation above the tower.
    staging=cap["xy"]-.29*across+.045*ridge
    xyz=cloud(link.image["depth"])
    area=(np.linalg.norm(xyz[:,:,:2]-staging,axis=2)<.09)&(link.image["depth"]>0)
    if area.sum()<500 or np.percentile(np.abs(xyz[area,2]-z),98)>.007:
        raise RuntimeError("staging patch not visibly clear")
    staged=transfer(link,get("roof"),[*staging,z],np.pi/2)
    check_axis(staged,np.array([0.,1.]),"regrasp")
    result=transfer(link,get("roof"),[*cap["xy"],cap["top"]],yaw-np.pi/2)
    check_axis(result,ridge,"roof")
    top=result["top"]
    link.move("home",[(HOME,[.68,.68],1.5)])
    observations=[]
    for i in range(3):
        data=link.sense(2)
        visible=find_top(cloud(data["depth"]),data["head"],"roof",top-DIMS["roof"][2])
        near=[o for o in visible if np.linalg.norm(o["xy"]-result["xy"])<.014]
        if len(near)!=1 or min(data["grip"])<.60:
            raise RuntimeError("roof or release not visible after withdrawal")
        check_axis(near[0],ridge,"home")
        observations.append(near[0]["xy"])
        link.save("home"+str(i))
    drift=np.max(np.linalg.norm(np.subtract(observations,observations[0]),axis=1))
    event("final",centers=observations,drift=drift)
    if drift>.006:
        raise RuntimeError("roof position unstable after release")
    return "placements_verified"


if __name__=="__main__":
    try:
        status=main(sys.argv[1])
    except Exception as exc:
        import traceback
        traceback.print_exc()
        status=str(exc)
    Path("report.json").write_text(json.dumps(dict(status=status)))
