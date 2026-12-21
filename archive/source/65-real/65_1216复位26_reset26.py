"""Reset only. Freshly observed vertical escape and manufacturer home."""
from tower27 import *
from bridge25 import line,screen_path

RUN='reset-after26'

def observe(t,closed=False):
    samples=[]
    for i in range(2):
        o=t.link.observe();s=o['state'];q=pose(s['q']);w=s['grips']
        need(o['recording']['healthy'] and all(v['stamp_s']>t.last.get(k,0) for k,v in o['frames'].items()),'stale frame or recording')
        t.last={k:v['stamp_s'] for k,v in o['frames'].items()}
        need(all(abs(v)<.03 for v in w) if closed else all(.68<v<.82 for v in w),'unexpected gripper state')
        dep=decode_depth(raw(o)['depth']);xyz,h,b=surface(dep,t.base['long'])
        need(mm(b['center'][:2],t.orig)<.012*1000 and max(abs(np.array(h)-t.ref))<5,'board movement')
        samples.append(s);t.link.note('board_check',seq=o['seq'],board=json_from(b),grips=w)
        if not i:time.sleep(.12)
    need(np.max(abs(np.subtract(samples[0]['q'],s['q'])))<.005,'arm moving')
    return s,q,w

def send(t,s,stage,**kw):
    t.link.checked_start=s
    reply=t.link.execute(dict(side='both',stage=stage,**kw))
    print(stage,reply['id'],reply['outcome'],flush=True)
    need(reply['outcome']=={'home':'home','empty_close':'done'}.get(stage,'settled'),'unsettled '+stage)
    t.moves.append(stage)

def reset(t):
    # Two fresh observations before committing to any motion. Never run the tower loop.
    s,q,a,h=t.measure(True);time.sleep(.15);s,q2,a,h=t.measure(True)
    need(np.max(abs(q-q2))<.004 and min(v['gap'] for v in a)>6 and max(abs(h))<4,'unstable initial geometry')
    q=q2;initial=points(q);w=s['grips']
    full=line(q,np.array([0.,0.,.094]),10)
    t.link.note('retreat_plan',report=screen_path(t,full,w,False))
    for j,step in enumerate([.007,.011,.013,.014,.014,.014,.014,.009]):
        path=line(q,np.array([0.,0.,step]),1)
        need(np.max(abs(path[1]-q))<.065,'step size')
        cl=screen_path(t,path,w,False);t.link.note('exit_clear',report=cl)
        send(t,s,'exit' if j else 'lift_clear',kind='segment',path=path.tolist(),speed=.085 if j<2 else .135,trim_rounds=0,settle_s=.30,follow_limit_rad=.075,accuracy_rad=.016,last=j==7)
        prev=points(q);s,q,w=observe(t);actual=points(q);delta=actual-prev
        print('exit mm',np.round((actual-initial)[:,2]*1000,2),flush=True)
        need(np.all(delta[:,2]>.001) and np.max(abs(delta[:,2]-step))<.006 and np.max(abs(delta[:,:2]))<.004 and np.max(abs(actual[:,:2]-initial[:,:2]))<.009,'unexpected retreat')
    need(np.min(points(q)[:,2]-t.floor)>.085,'not clear of workspace')
    cl=screen_path(t,np.array([q,q]),[w,[0.,0.]],False);need(cl['min_floor_mm']>65,'empty close not clear')
    t.link.note('close_in_air',report=cl);send(t,s,'empty_close',kind='grip',radians=0.,settle_s=.5)
    s,q,w=observe(t,True)
    report=checked(t.arms,t.scene,0,np.linspace(q,np.zeros_like(q),65),np.tile(w,(65,1)))
    need(report['min_floor_mm']>60 and report['arm_gap_bound_mm']>65,'home envelope')
    t.link.note('nominal_home_screen',report=report);send(t,s,'home',kind='home')
    for i in range(3):
        time.sleep(.15);s=t.link.state_payload();q=pose(s['q']);w=s['grips']
        need(np.max(abs(q))<.06 and max(abs(np.array(w)))<.03 and abs(s['lift_m']-.5)<.004 and abs(s['head_pitch_rad']-.179474)<.003 and abs(s['head_yaw_rad'])<.003,'home readback')
        t.link.note('home_verified',index=i+1,state=s)
    o=t.link.observe();t.link.note('reset_complete',seq=o['seq'],state=o['state'])
    return o['state']

if __name__=='__main__':
    need(sys.argv[1:]==['--live-once'] and __debug__,'reset invocation')
    started=time.time();channel.SOURCE_ADDRESS=('CONFIGURE_DEVICE_HOST',0)
    channel.UPLOADS=(*channel.UPLOADS,(HERE/'film26.py','film26.py'))
    l=ViewLink(RUN,'both',HERE/'reset_sdk26.py',monitor_script=HERE/'monitor26.py');t=Trial(l)
    result=dict(started=started,status='blocked',moves=t.moves)
    try:
        l.note('launch',task='reset_only',started=started,sha256=hashlib.sha256(Path(__file__).read_bytes()).hexdigest())
        l.start();result['session']=l.session;result['final']=reset(t);result['status']='home_verified'
    except Exception as exc:
        result['error']=repr(exc);l.note('hold',reason=repr(exc));raise
    finally:
        result['control_end']=time.time()
        try:
            if hasattr(l,'session'):l.finish()
            else:
                if hasattr(l,'ssh'):l.ssh.close()
                l.log.close()
        finally:
            result.update(verified=l.package_verified,sealed=l.sealed,elapsed_s=time.time()-started)
            (l.root/'outcome.json').write_text(dump(result),encoding='utf8');print(result,flush=True)
