"""Measured long-board bridge transport and release. No connection at import."""
import numpy as np
from bridge_check import chains,task,PlaceOnSupport,checked,mm,pose,fk,solve,need,load,m,dump,raw,decode_depth,board_surface,DIMS
from support_audit import audit_frame
from board_access import outline
from robot import LIMIT
import cv2,time


def tips(q):return np.array([fk(i,v)[0] for i,v in enumerate(q)])

def shift(q,d):
    return np.array([solve(i,fk(i,v)[0]+d,fk(i,v)[1],v) for i,v in enumerate(q)])


def line(q,delta,n):
    path=[q];start=tips(q);rots=[fk(i,v)[1] for i,v in enumerate(q)]
    for f in np.linspace(0,1,n+1)[1:]:
        path.append(np.array([solve(i,start[i]+f*delta,rots[i],v) for i,v in enumerate(path[-1])]))
    return np.array(path)


def screen_path(t,path,w,contact=True,scene=None):
    need(2<=len(path)<=15 and np.max(abs(np.diff(path,axis=0)))<.24,'sample path jump')
    need(np.all(path>LIMIT[0]+.005) and np.all(path<LIMIT[1]-.005) and np.max(abs(path[:,:,5]))<1.735,'path joint margin')
    widths=np.tile(w,(len(path),1)) if np.ndim(w)==1 else np.asarray(w)
    r=checked(t.arms,t.scene if scene is None else scene,0,path,widths,('long',) if contact else ())
    need(r['min_floor_mm']>9 and r['arm_gap_bound_mm']>65 and r['fk_delta_mm']<.5,'mesh clearance')
    return r


def matched(q,path):
    rel=np.subtract(*tips(q))
    for v in path:
        need(np.linalg.norm(np.subtract(*tips(v))-rel)<.0045,'pair shape')


def plan_bridge(t,q,opening):
    # Fit both previously surveyed posts only when this run also saw the two posts.
    refs=load(m/'base.json');supports=refs[-1]['supports']
    for k,b in supports.items():
        need(mm(b['center'],refs[0]['supports'][k]['center'])<6 and mm(b['center'],t.base[k]['center'])<16,'pillar scene changed')
    scene={k:dict(v,placed=True) for k,v in supports.items()};scene['base_board']=dict(dims=DIMS['long'])
    check=PlaceOnSupport(task()[2],scene,7.)
    source=t.scene['long'];goal=check.goal;d=np.subtract(goal['center'][:2],t.orig)
    need(.115<d[0]<.153 and .030<d[1]<.078,'unrecognized transfer')
    failed=[];up=shift(q,[0,0,.011]);g=np.asarray(opening)
    for x in (.127,.125,.123,.121):
        try:
            delta=np.array([x,d[1],0.]);target=np.array(t.orig)+delta[:2]
            b=dict(status='surface',center=[*target,goal['support_z']+.02],axis=source['axis'],end_top_m=[goal['support_z']+.02]*2)
            r=check.assess(b);need(r['action']=='check_contact','nominal support '+str(r))
            # Same attitude throughout the two-arm transfer. Densify near extension.
            rise=line(up,np.array([0,0,.050]),3)
            cross=[rise[-1]];ref=tips(rise[-1]);rots=[fk(i,v)[1] for i,v in enumerate(q)]
            for u in np.linspace(0,1,15)[1:]:
                f=1-(1-u)**1.65
                cross.append(np.asarray([solve(i,ref[i]+f*delta,rots[i],v) for i,v in enumerate(cross[-1])]))
            cross=np.asarray(cross);seat=line(cross[-1],np.array([0,0,-.020]),3)
            # After release withdraw vertically until the pads clear the board, then retreat.
            withdraw=line(seat[-1],np.array([0,0,.017]),3)
            withdraw=np.concatenate([withdraw,line(withdraw[-1],np.array([-.064,0,.026]),6)[1:]])
            goal_obj=dict(source,center=(np.asarray(source['center'])+delta[:2]).tolist(),support_z=t.floor+.038)
            phases={'rise':rise,'cross':cross,'seat':seat};reports={}
            for name,path in phases.items():
                matched(q,path);reports[name]=screen_path(t,path,g)
                for v in path:
                    offset=(tips(v)-tips(q)).mean(0)
                    board=dict(source,center=(np.array(source['center'])+offset[:2]).tolist(),dims=[.388,.080,.020]);bottom=t.floor+offset[2]
                    for key,obj in t.scene.items():
                        if key=='long':continue
                        if cv2.intersectConvexConvex(outline(board),outline(obj))[0]>0:
                            if key in supports and name=='seat':need(bottom>=t.floor+.038,'premature contact')
                            else:need(bottom>obj['support_z']+obj['dims'][2]+.009,'payload clearance '+key)
            reports['release']=screen_path(t,np.array([seat[-1]]*2),[g,[.77]*2])
            reports['withdraw']=screen_path(t,withdraw,[.77,.77],False,dict(t.scene,long=goal_obj))
            return dict(paths=phases,withdraw=withdraw,target=target,delta=delta,supports=supports,check=check,reports=reports,footprint=r,goal_obj=goal_obj)
        except (ValueError,RuntimeError) as exc:failed.append((x,str(exc)))
    raise RuntimeError('no supported route '+str(failed))


def observe(t):
    o=t.link.observe();ts={k:o['frames'][k]['stamp_s'] for k in ('head','left','right','depth')}
    need(all(v>t.last[k] for k,v in ts.items()),'stale image');t.last=ts
    return o['state'],decode_depth(raw(o)['depth']),o['seq']


def held(s,g):
    grips=np.asarray(s['grips']);need(np.max(abs(grips-g))<.018 and np.all((grips>.444)&(grips<.56)),'load changed')


def execute(t,s,stage,cmd):
    t.link.checked_start=s
    reply=t.link.execute(dict(cmd,side='both',stage=stage))
    need(reply['outcome'] in ('settled','done') and reply['session']==t.link.session,'unsettled '+stage)
    t.moves.append(stage);print(stage,reply['id'],reply['outcome'],flush=True)
    time.sleep(.25)


def paired(t,s,stage,path,g):
    q=pose(s['q']);held(s,g);p=path.copy();p[0]=q
    need(np.max(abs(tips(q)-tips(path[0])))<.006,'pair start drift');matched(q,p)
    cl=screen_path(t,p,s['grips']);t.link.note('pair_checked',stage=stage,report=cl)
    interval=[max(.444,float(min(g)-.019)),min(.56,float(max(g)+.019))]
    execute(t,s,stage,dict(kind='paired',path=p.tolist(),chains=chains(),grip=interval,speed_mps=.016 if 'seat' in stage else .044))
    s,dep,seq=observe(t);held(s,g);q=pose(s['q']);need(np.max(abs(tips(q)-tips(p[-1])))<.006,'pair endpoint drift')
    return s,dep


def support_pair(t,plan,phase):
    samples=[];check=plan['check'];last=None
    for _ in range(4):
        s,dep,seq=observe(t)
        surf=board_surface(dep,check.goal,DIMS['long']);review=check.check(phase,surf)
        audit=audit_frame(dep,'long',plan['supports'],{'seat':'seated','unload':'released','release':'released','withdraw':'withdrawn'}[phase])
        t.link.note('seat_evidence',phase=phase,seq=seq,evidence=json_from(dict(surface=surf,review=review,audit=audit)))
        good=review['action']=='check_contact' and audit['release_risk']=='no_gap_detected' and len(audit['ends'])==2 and all(abs(v['observed_gap_mm'])<4 for v in audit['ends'].values())
        if good:
            if last is not None and mm(last['center'],surf['center'])<3 and max(abs(np.subtract(samples[-1]['grips'],s['grips'])))<.007:
                return s,surf,len(audit['ends']),len(samples)+1
            last=surf;samples=[s]
        else:last=None;samples=[]
        time.sleep(.1)
    return s,None,0,0


def json_from(value):
    import json
    return json.loads(dump(value))


def place(t,s,c,g,plan):
    completed=[];paths=plan['paths'];target=plan['target'];check=plan['check']
    for stage in ('rise','cross','seat'):
        path=paths[stage];s,dep=paired(t,s,stage,path,g);completed.append(stage)
        if stage=='seat':
            s,surf,ends,frames=support_pair(t,plan,'seat');held(s,g)
            if surf is None:break
            for action,angle in [('unload',.56),('release',.77)]:
                q=pose(s['q']);t.audit(q,q,s['grips'],[angle]*2,True)
                execute(t,s,action,dict(kind='grip',radians=angle,settle_s=.42,observed_ends=ends,support_frames=frames))
                s,surf,ends,frames=support_pair(t,plan,action)
                need(surf is not None and min(s['grips'])>angle-.09,'release check '+action)
            w=plan['withdraw'].copy();w[0]=pose(s['q'])
            scene=dict(t.scene,long=plan['goal_obj']);screen_path(t,w,s['grips'],False,scene)
            execute(t,s,'withdraw',dict(kind='segment',path=w.tolist(),speed=.14,trim_rounds=0,accuracy_rad=.012,follow_limit_rad=.075,settle_s=.35))
            s,surf,ends,frames=support_pair(t,plan,'withdraw');need(surf is not None and min(s['grips'])>.68,'bridge verification')
            t.link.note('verified_placement',part='base_board',count=3,surface=json_from(surf),state=s)
            return s,surf
        center=t.orig if stage=='rise' else target
        dz=(tips(pose(s['q']))-tips(c))[:,2].mean()
        obj=dict(t.base['long'],center=list(center),support_z=t.floor+dz)
        v=board_surface(dep,obj,DIMS['long'])
        t.link.note('transport_observation',stage=stage,surface=json_from(v))
        if v['status']!='surface' or mm(v['center'][:2],center)>14 or max(abs(np.array(v['end_top_m'])-obj['support_z']-.02))>.006:break
        if stage=='cross' and check.assess(v)['action']!='check_contact':break
    # Only reverse a known, completed path with a retained grasp, never retry an uncertain write.
    for name in completed[::-1]:s,dep=paired(t,s,'reverse_'+name,paths[name][::-1],g)
    return s,None
