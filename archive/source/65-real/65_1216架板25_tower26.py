"""Single high-level board experiment. Imports are inert. Run from the workspace root."""
import sys, time, json, hashlib
from pathlib import Path
HERE=Path(__file__).resolve().parent
sys.path.insert(0,str(HERE.parent))
from refine import (np, m, load, raw, pose, mm, need, dump, ViewLink, decode_depth,
                    arm_models, checked, fk, solve, Rotation, geometry, inventory,
                    image_measure, extra_edges, depth_geometry, board_surface, DIMS)
from viewlink import channel
import cv2
from tower_perception import Wrist
from bridge25 import plan_bridge,place,task,json_from

SIDES=('left','right')
JOB='board-onecmd-26'
PRIOR=m/'post-runs/board-onecmd-25'

def checkpoint():
    manifest=load(PRIOR/'manifest.json')
    need(hashlib.sha256((PRIOR/'manifest.json').read_bytes()).hexdigest()=='8a7e717e4e760f0635a0e2fe42eb14dd9e7af5bca9f4f40cd986c2a43b5e4b00','source archive changed')
    for fn in ('station.jsonl','s006_head.jpg'):
        need(hashlib.sha256((PRIOR/fn).read_bytes()).hexdigest()==manifest['files'][fn]['sha256'],'source changed')
    rows=list(map(json.loads,(PRIOR/'station.jsonl').read_bytes().splitlines()))
    need(rows[-1]['event']=='frames' and rows[-1]['seq']==6 and rows[-4]['event']=='receipt' and rows[-4]['reply']['outcome']=='settled' and all(r['event']=='frames' for r in rows[-3:]),'previous request unresolved')
    return pose(rows[-1]['state']['q'])

def visible_post(head):
    def patch(data):
        x=cv2.imdecode(np.frombuffer(data,np.uint8),1).astype(float)[378:445,460:506]
        return (x[:,:,2]-x[:,:,0]>23)&(x[:,:,2]>90)
    ref=patch((PRIOR/'s006_head.jpg').read_bytes());live=patch(head)
    overlap=float((ref&live).sum()/max(1,(ref|live).sum()))
    need(overlap>.63 and live.sum()>350,'left post patch changed')
    return overlap


def points(q):
    return np.array([fk(i,v)[0] for i,v in enumerate(q)])


def projected_offset(frame,joints,side,top,cue):
    eye=Wrist((cv2.imdecode(np.frombuffer(frame,np.uint8),1),joints),side)
    image=eye.project(eye.tcp[:2]+np.array([[0.,0.],[.001,0.]]),top)
    poly=np.asarray(cue['polygon']);u,v=image[0]
    need(poly[0,1]<v<poly[3,1] and np.all(np.isfinite(image)),side+' projection out of view')
    slopes=(poly[[3,2],0]-poly[:2,0])/(poly[[3,2],1]-poly[:2,1])
    borders=poly[:2,0]+slopes*(v-poly[:2,1])
    du,dv=image[1]-image[0];scale=du-dv*slopes.mean()
    need(1<abs(scale)<5 and borders[0]<u<borders[1],side+' invalid local projection')
    return float((borders.mean()-u)/scale*.001),float(scale)


def wrists(frames,state,top):
    readings=[]
    for i,side in enumerate(SIDES):
        a=image_measure(frames[side],state['positions'],side,top,'long')
        b=extra_edges(frames[side],state['positions'],side,top,DIMS['long'])
        cue=a.get('pixel_cue')
        need(cue and a.get('contact',{}).get('status')=='no_veto',side+' uncertain jaw coverage '+str(a.get('contact',{}).get('reason')))
        xs=[x['target']['center'][0]-x['source']['center'][0] for x in (a,b) if x.get('action')=='measured' and 54<x['width_mm']<80]
        px=cue['center_px']*(1 if i else -1)
        need(xs and np.ptp(xs)<.006 and abs(px)<35 and cue['gap_px']>0 and abs(cue['angle'])<14,side+' wrist ambiguity '+str((px,xs,cue['gap_px'],cue['angle'])))
        metric=float(np.mean(xs))
        projected,scale=projected_offset(frames[side],state['positions'],side,top,cue)
        need(max(abs(metric),abs(projected))<.010 and abs(projected-metric)<.003,side+' edge disagreement')
        readings.append(dict(px=px,dx=(metric+projected)/2,metric=metric,projected=projected,scale=scale,gap=cue['gap_px'],angle=cue['angle'],edges=xs))
    return readings


def finger_bands(arm,q,width):
    _,links=arm.fk(q,width)
    return [geometry.pt(links[k],vert) for k,vert in arm.mesh.items() if k.endswith(('gripper_left_link','gripper_right_link'))]


def register(arms,q,widths,xyz):
    # Independent check of the transverse offset at the visible near fingers.
    offsets=[]
    for i,v in enumerate(q):
        cloud=min(finger_bands(arms[i],v,widths[i]),key=lambda f:f[:,0].min())*1000
        lo=cloud[:,2].min()+16
        patch=cloud[(cloud[:,2]>lo)&(cloud[:,2]<lo+30)]
        x,y=np.median(patch[:,:2],axis=0)
        match=xyz[(xyz[:,:,2]>lo)&(xyz[:,:,2]<lo+30)&(abs(xyz[:,:,1]-y)<54)&(abs(xyz[:,:,0]-x)<46)]
        need(len(match)>35 and np.ptp(np.percentile(match[:,0],[10,90]))<22,'finger depth not localized')
        offsets.append(float(x-np.median(match[:,0])))
    need(np.ptp(offsets)<13,'registration disagreement '+str(offsets))
    return offsets


def surface(dep,obj):
    model=depth_geometry(dep)
    xyz=model.origin+model.rays*dep[:,:,None]
    x,y=np.subtract(xyz[:,:,:2],np.array(obj['center'])*1000).transpose(2,0,1)
    heights=[]
    for mid in [-65,0,65]:
        z=xyz[(abs(x)<16)&(abs(y-mid)<16),2]
        need(len(z)>55 and np.ptp(np.percentile(z,[15,85]))<10,'missing or tilted board strip')
        heights.append(float(np.median(z)))
    need(np.ptp(heights)<6,'uneven board')
    measured=board_surface(dep,dict(obj,support_z=np.median(heights)*.001-.020),obj['dims'])
    need(measured['status']=='surface' and mm(measured['center'][:2],obj['center'])<13 and abs(measured['axis'][1])>.98,'board not localized '+str(measured))
    return xyz,heights,measured


def followed(previous,target,actual):
    requested=np.max(abs(target-previous),axis=1)
    residual=np.max(abs(actual-target),axis=1)
    spatial=np.max(abs(points(actual)-points(target)),axis=1)
    need(np.all(spatial<.0045) and np.all(residual<.012),'endpoint outside tolerance')
    for i in range(2):
        if requested[i]<.003 and spatial[i]<.0008 and residual[i]<.003:
            continue
        if requested[i]>.0006:
            step=target[i]-previous[i]
            need(float((actual[i]-previous[i])@step)>.08*float(step@step),'motion not followed '+SIDES[i])


def off_center(a):
    return a['gap']<=6 or max(abs(x) for x in [a['projected'],*a['edges']])>.004 or abs(a['px'])>17

def restore_gap(q,a,arms,w,floor,top):
    # A narrow image gap only permits a single outward/upward adjustment above the plank.
    need(a[0]['gap']<=6 and a[1]['gap']>6 and a[0]['px']>17 and not off_center(a[1]),'unexpected gap condition')
    need(len(a[0]['edges'])==2 and max(abs(x) for x in a[0]['edges'])<.003 and abs(a[0]['projected'])<.002,'uncertain board center')
    need(all(.68<g<.82 for g in w) and min(points(q)[:,2])>floor+.025,'not above board')
    t=q.copy();p,r=fk(0,q[0]);t[0]=solve(0,p+[.0015,0,.0015],r,q[0])
    for v in np.linspace(q,t,9):
        for i in range(2):
            need(min(f[:,2].min() for f in finger_bands(arms[i],v[i],w[i]))>max(top,floor+.020)+.003,'finger too low to recenter')
    return t

def suggest(q,readings,floor):
    need(min(a['gap'] for a in readings)>6,'restore clearance before descent')
    # Keep the reach direction along the board, level the two pads in small steps.
    angles=[np.arctan(r[2,1]/r[0,1]) for _,r in [fk(i,v) for i,v in enumerate(q)]]
    z=points(q)[:,2]-floor
    need(np.all((z>.013)&(z<.052)) and max(abs(np.asarray(angles)))<.16,'outside near envelope')
    level=max(abs(np.array(angles)))>.024
    off=[off_center(a) for a in readings]
    center=any(off)
    if not level and not center and np.max(z)<.018:
        return 'close',q
    stage='servo' if level or center else 'down'
    targets=[]
    for i,v in enumerate(q):
        a=readings[i];p,r=fk(i,v)
        angle=np.clip(angles[i],-.034,.034) if level else 0
        rot=Rotation.from_rotvec([0,angle,0]).as_matrix()@r
        # Apply the correction on the side that actually requested it.
        dx=0.
        if off[i]:
            bound=.002 if z[i]>.027 else .001
            dx=np.clip(.35*a['dx'],-bound,bound)
            need(a['gap']-abs(dx*1000*a['scale'])>6,'insufficient projected jaw clearance')
            need(abs(a['px']-dx*1000*abs(a['scale']))<a['gap']+abs(a['px'])-6,'projected edges')
        dz=-min(.0055,max(0,z[i]-.0164)) if stage=='down' else 0.
        targets.append(solve(i,p+[dx,0,dz],rot,v))
    return stage,np.asarray(targets)


class Trial:
    def __init__(self,link):
        self.link=link;self.arms=arm_models();self.base=load(m/'bridge_paths.json')['scene']
        self.start=checkpoint()
        self.last={};self.offset=None;self.ref=None;self.moves=[];self.floor=None;self.gap_history=[]

    def capture(self,approach=True):
        for i in range(3):
            try:return self.measure(approach)
            except RuntimeError as exc:
                if i==2 or not str(exc).startswith(('board not localized','left wrist ambiguity','right wrist ambiguity','left uncertain','right uncertain','missing or tilted','left edge disagreement','right edge disagreement','registration conflict')):raise
                self.link.note('observe_again',reason=str(exc));time.sleep(.10)

    def measure(self,approach):
        o=self.link.observe();s=o['state'];q=pose(s['q']);w=s['grips'];frames=raw(o)
        ts={k:o['frames'][k]['stamp_s'] for k in ('head','left','right','depth')}
        need(all(t>self.last.get(k,0) for k,t in ts.items()),'repeated frame');self.last=ts
        dep=decode_depth(frames['depth']);xyz,h,b=surface(dep,self.base['long'])
        if self.ref is None:
            need(np.max(abs(q-self.start))<.012 and all(.68<g<.82 for g in w),'start changed')
            f,pieces=inventory(frames['head'],dep)
            need(abs(f-.754)<.004 and max(abs(np.array(h)-1000*f-20))<5,'table mismatch')
            self.floor=max(f,.7549);self.orig=b['center'][:2]
            for k in ['short','left_base','right_base']:
                obj=self.base[k];hits=[p for p in pieces if p['kind']==obj['kind'] and mm(p['center'],obj['center'])<20]
                if k=='left_base' and not hits:
                    overlap=visible_post(frames['head'])
                    self.link.note('left_post_partly_occluded',overlap=overlap,exclusion_mm=[102,102,46])
                    obj.update(axis=[1.,0.],dims=[.084,.080,.042])
                    continue
                need(len(hits)==1,'near obstacle unobserved '+k);obj['center']=hits[0]['center']
            self.offset=register(self.arms,q,w,xyz)
            self.ref=np.asarray(h)
            self.link.note('scene',floor=float(f),objects=json.loads(dump(pieces)),offset_mm=self.offset)
        need(mm(b['center'][:2],self.orig)<10,'board shifted')
        rise=np.asarray(h)-self.ref
        a=[]
        if approach:
            need(all(.68<g<.82 for g in w) and max(abs(rise))<4.5,'open grasp or board changed')
            try:a=wrists(frames,s,b['center'][2])
            except RuntimeError as error:
                self.link.note('wrist_check',seq=o['seq'],reason=str(error));raise
            self.gap_history.append([a[0]['gap'],a[1]['gap'],b['center'][2]])
            cx=points(q)[:,0]+[v['dx'] for v in a]
            shift=1000*(cx-b['center'][0]);need(max(abs(shift-self.offset))<11 and np.ptp(cx)<.010,'registration conflict '+str((shift,self.offset)))
            self.scene={}
            for k,obj in self.base.items():
                self.scene[k]=dict(obj,center=[obj['center'][0]+np.mean(shift)/1000,obj['center'][1]],support_z=self.floor,dims=(np.array(obj['dims'])+[.018,.022,.004]).tolist())
            self.scene['long']=dict(self.base['long'],center=[float(cx.mean()),b['center'][1]],axis=[float((cx[0]-cx[1])/.25),1.],support_z=self.floor,dims=[.376,.070,.020])
        event=dict(seq=o['seq'],wrist=a,rise_mm=rise.tolist(),surface=b,grips=w,tcp=points(q).tolist())
        self.link.note('measurement',**json.loads(dump(event)))
        print('frame',o['seq'],'px',[round(x['px'],1) for x in a],'tcp mm',np.round((points(q)[:,2]-self.floor)*1000,1),'rise',rise.round(1),'grips',np.round(w,3),flush=True)
        return s,q,a,rise

    def audit(self,q,t,w,w2,contact=False):
        need(np.isfinite(t).all() and np.max(abs(t-q))<.095 and np.max(abs(t[:,5]))<1.745,'joint bounds')
        path=np.linspace(q,t,6);widths=np.linspace(w,w2,6)
        r=checked(self.arms,self.scene,0,path,widths,('long',) if contact else ())
        need(r['min_floor_mm']>9 and r['arm_gap_bound_mm']>65 and r['fk_delta_mm']<.5,'clearance '+str(r))
        return r

    def send(self,s,stage,t=None):
        q=pose(s['q']);w=s['grips'];cmd=dict(side='both',stage=stage)
        if stage in ('close','open'):
            target=.42 if stage=='close' else .77
            r=self.audit(q,q,w,[target]*2,True)
            cmd.update(kind='grip',radians=target,settle_s=.48)
        else:
            loaded=stage in ('lift','return')
            r=self.audit(q,t,w,w,loaded)
            if loaded:
                diff=points(t)-points(q)
                need(np.linalg.norm(diff[0]-diff[1])<.005 and np.max(abs(diff[:,:2]))<.004 and max(abs(diff[:,2]))<.015,'paired motion mismatch')
                cmd['grip']=[.444,.56]
            cmd.update(kind='segment',path=[q.tolist(),t.tolist()],speed=.07 if loaded else .105,trim_rounds=0,accuracy_rad=.012,settle_s=.34,follow_limit_rad=.075)
        self.link.note('clearance',stage=stage,report=r);self.link.checked_start=s
        reply=self.link.execute(cmd)
        need(reply['outcome'] in ('settled','done') and reply['session']==self.link.session,'unsettled '+stage)
        self.moves.append(stage);print(stage,reply['id'],reply['outcome'],flush=True)

    def confirm(self,approach):
        s,q,a,h=self.capture(approach);time.sleep(.09);s2,q2,b,k=self.capture(approach)
        need(np.max(abs(q-q2))<.004 and max(abs(h-k))<3 and max(abs(np.subtract(s['grips'],s2['grips'])))<.007,'unstable readings')
        return s2,q2,b,k

    def run(self):
        s,q,a,h=self.confirm(True)
        if min(v['gap'] for v in a)<=6:
            s,q,a,h=self.capture(True)
            history=np.array(self.gap_history[-3:])
            need(max(history[:,0])<=6 and min(history[:,1])>6 and np.ptp(history[:,0])<3,'unstable gap')
            t=restore_gap(q,a,self.arms,s['grips'],self.floor,max(history[:,2]))
            self.send(s,'servo',t);prev=q;s,q,a,h=self.confirm(True);followed(prev,t,q)
            need(min(min(v[:2]) for v in self.gap_history[-2:])>6 and points(q)[0,2]>=points(prev)[0,2]-.0005,'clearance recovery unconfirmed')
        for _ in range(16):
            if any(points(q)[i,2]-self.floor<=.027 and off_center(v) for i,v in enumerate(a)):
                s,q,a,h=self.confirm(True)
            stage,t=suggest(q,a,self.floor)
            if stage=='close':
                s,q,a,h=self.confirm(True)
                if suggest(q,a,self.floor)[0]=='close':break
                continue
            need(np.max(abs(points(t)-points(self.start)))<.033 and np.max(abs(t-q))>.0007,'local step unavailable')
            self.send(s,stage,t);prev=q;s,q,a,h=self.capture()
            followed(prev,t,q)
        else:raise RuntimeError('no convergence')
        for i,v in enumerate(q):
            heights=[1000*(f[:,2].min()-self.floor) for f in finger_bands(self.arms[i],v,.48)]
            need(min(heights)>9 and max(heights)<15 and np.ptp(heights)<3,'pad depth '+str(heights))
        preview=plan_bridge(self,q,[.48,.48]);self.link.note('bridge_preflight',delta=preview['delta'].tolist(),mesh=preview['reports'],support=json_from(preview['footprint']))
        s,q2,a,h=self.confirm(True)
        need(np.max(abs(q2-q))<.004 and suggest(q2,a,self.floor)[0]=='close','grasp scene changed')
        self.send(s,'close');s0,c,_,base=self.confirm(False)
        need(max(abs(base))<4 and np.max(abs(c-q))<.006,'source disturbed')
        grip=np.asarray(s0['grips']);held=bool(np.all((grip>.444)&(grip<.56)) and np.ptp(grip)<.055)
        verified=False;back=s0
        if held:
            try:plan=plan_bridge(self,c,grip)
            except (ValueError,RuntimeError) as exc:
                self.link.note('route_changed',reason=str(exc));held=False
            s0,c2,_,base=self.confirm(False)
            need(np.max(abs(c2-c))<.004 and max(abs(base))<4 and max(abs(np.subtract(s0['grips'],grip)))<.008,'grip changed during planning')
            back=s0
        if held:
            up=np.array([solve(i,fk(i,v)[0]+[0,0,.011],fk(i,v)[1],v) for i,v in enumerate(c)])
            self.audit(up,c,grip,grip,True);self.send(s0,'lift',up)
            su,u,_,rise=self.confirm(False);dz=1000*(points(u)-points(c))[:,2]
            need(max(abs(np.subtract(su['grips'],grip)))<.018 and min(dz)>5 and max(dz)<15,'load changed')
            verified=bool(min(rise-base)>6 and max(abs(rise-base-np.mean(dz)))<4 and np.ptp(rise-base)<4)
            self.link.note('test_lift',verified=verified,object_mm=(rise-base).tolist(),arms_mm=dz.tolist())
            if verified:
                su,surf=place(self,su,c,grip,plan)
                if surf is not None:
                    self.link.note('next_stage',progress=3,order=[v.part for v in task()[3:]],state=su,base_board=json_from(surf))
                    return 'base_board_verified'
                su,u,_,rise=self.confirm(False)
                need(min(rise-base)>5 and max(abs(np.subtract(su['grips'],grip)))<.018,'source return check')
            self.send(su,'return',c);back,v,_,down=self.confirm(False)
            need(max(abs(down-base))<3 and np.max(abs(points(v)-points(c)))<.003,'support not confirmed')
        self.send(back,'open');end,_,_,rest=self.confirm(False)
        need(max(abs(rest))<4 and all(.68<g<.82 for g in end['grips']),'release unconfirmed')
        return 'lift_verified_returned' if verified else 'grasp_unverified_released_at_source'


def launch():
    started=time.time();channel.SOURCE_ADDRESS=('CONFIGURE_DEVICE_HOST',0)
    module=HERE.parents[2]/'成果展示'/'Isaac_EX001搭塔'/'paired_feedback_lean.py'
    channel.UPLOADS=(*channel.UPLOADS,(module,module.name))
    link=ViewLink(JOB,'both',HERE/'bridge_sdk25.py');result=dict(launches=1,started=started,status='blocked',manual_interventions=0)
    try:
        trial=Trial(link);result['moves']=trial.moves
        link.note('launch',task='base_board',order=[v.part for v in task()[2:]],started=started,sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
        link.start();result['session']=link.session;result['status']=trial.run()
    except Exception as exc:
        result['error']=repr(exc);link.note('hold',reason=repr(exc));raise
    finally:
        result['control_end']=time.time()
        try:
            if hasattr(link,'session'):link.finish()
            else:
                if hasattr(link,'ssh'):link.ssh.close()
                link.log.close()
        finally:
            result.update(verified=link.package_verified,sealed=link.sealed,elapsed_s=time.time()-started)
            (link.root/'outcome.json').write_text(dump(result),encoding='utf8');print(result,flush=True)

if __name__=='__main__':
    need(sys.argv[1:]==['--live-once'] and __debug__,'explicit single launch required')
    launch()
