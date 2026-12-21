"""Single stage of the first support, fixed EX001 station. No retry of motor writes."""
from sdk65_session import *
from x2robot.sdk import GripperPosition,JointPositions
from sdk_checks import _jaw
from robot import LIMIT
import sys
here=Path(__file__).parent
P=json.loads((here/'plan.json').read_bytes())
plan=P['left_base_offline.json']['plan']
p=plan['phases']
start=np.array(plan['start'])
def record(name,**args):
    line=json.dumps(dict(ts=time.time(),event=name,**args))
    with (ROOT/'stage.jsonl').open('a') as f:print(line,file=f)
    print(line,flush=True)
def check():
    require(r.system.get_static_info(timeout=2).device_sn==SERIAL and check_rec(),'identity or recording')
    require(r.robot_control.get_manipulator_control_mode(timeout=2).mode==Mode.MANIPULATOR_JOINT_POSITIONS,'joint mode')
    require(abs(r.lift.get_lift_position(timeout=2).position-.5)<.002,'lift changed')
def state():
    a=r.state.get_all_joint_states(timeout=1)
    j=dict(zip(a.name,a.position,strict=True))
    q=np.array([[j[f'{s}_arm_joint{i}'] for i in range(1,7)] for s in ['left','right']])
    g=j['left_arm_gripper']
    require(np.isfinite(q).all() and np.isfinite(g) and np.max(abs(q[1]-start[1]))<.023,'stationary right arm')
    require(abs(j['lift_joint']-.5)<.002 and abs(j['head_pitch_joint']-.179)<.003 and abs(j['head_yaw_joint'])<.003,'base or camera shifted')
    return q[0],g
def look(tag):
    check()
    for name,fn in [('head',r.head_camera.get_rgb_image),('left',r.left_arm_camera.get_raw_image),('right',r.right_arm_camera.get_raw_image)]:
        m=fn(timeout=2)
        require(0<=time.time()-m.header.stamp.sec-m.header.stamp.nanosec*1e-9<.30,'image out of date')
        (ROOT/(tag+'_'+name+'.jpg')).write_bytes(m.data)
    q,g=state()
    record(tag,q=q.tolist(),g=g)
def grip(target,low,hi):
    check()
    answer=r.left_gripper.set_position(GripperPosition(position=target),timeout=3)
    require(answer.is_success,'jaw rejected')
    prev=None
    for i in range(24):
        time.sleep(.12)
        _,g=state()
        if low<=g<=hi and prev is not None and abs(prev-g)<.004:
            record('grip',actual=g,target=target)
            return g
        prev=g
    raise RuntimeError('grip not accepted '+str(g))
def segment(a,b,speed,grange):
    a,b=np.asarray(a)[0],np.asarray(b)[0]
    check()
    require(np.max(abs(state()[0]-a))<.035,'start')
    require(np.all(b>LIMIT[0]+.03) and np.all(b<LIMIT[1]-.03),'limits')
    ticks=int(np.ceil(max(.85,1.875*np.max(abs(b-a))/speed)/.035))
    prev=a
    for i in range(ticks+1):
        t=time.monotonic()
        if i%4==0:
            q,g=state()
            require(np.max(abs(q-prev))<.085 and grange[0]<=g<=grange[1] and check_rec(),'tracking, grip or recording')
        x=i/ticks
        prev=a+(b-a)*x**3*(10+x*(-15+6*x))
        reply=r.left_arm.set_joint_positions(JointPositions(positions=prev.tolist()),timeout=.6)
        require(reply.is_success,'joint command rejected')
        require(time.monotonic()-t<.25,'reply delayed')
        time.sleep(max(.0,.035-(time.monotonic()-t)))
    time.sleep(.4)
    q,g=state()
    record('endpoint',q=q.tolist(),g=g,residual=float(np.max(abs(q-b))))
    require(np.max(abs(q-b))<.035 and grange[0]<=g<=grange[1],'endpoint or grip')
def hover():
    check()
    stationary(r)
    from x2robot.sdk import RobotModeParam,RobotWorkMode
    require(abs(state()[1])<.02,'gripper initial state changed')
    reply=r.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.SDK),timeout=4)
    require(reply.is_success,'work mode unavailable')
    record('sdk_work_active')
    check()
    gate=Readback()
    for j in range(2):
        frame,ts=read_stationary(r,json.loads((here/'meta.json').read_bytes()),check_rec,gate)
        ground,items=inspect_stage(frame,'opening')
        require(abs(ground-P['observation.json']['table'])<.003,'table changed')
        for obj in P['observation.json']['objects']:
            near=min((x for x in items if x['kind']==obj['kind']),key=lambda x:np.linalg.norm(x['xy']-obj['xy']))
            require(np.linalg.norm(near['xy']-obj['xy'])<.007,'object moved '+obj['kind'])
            # Three other posts have 90 mm square keep-out envelopes in the checked plan.
            if obj['kind']=='post' and np.linalg.norm(np.subtract(obj['xy'],plan['grasp_tcp'][:2]))<.002:
                require(abs(np.dot(obj['axis'],near['axis']))>.99,'target rotated')
        record('opening',ground=ground)
    require(len(p['hover'])==1 and np.max(abs(state()[0]-start[0]))<.01,'start')
    grip(.79,.72,.85)
    segment(start,p['hover'][0],.215,(.70,.87))
    look('hover')
if __name__=='__main__':
    r=x2robot.connect('x2://127.0.0.1:50051',model='quanta_x1')
    try:
        require(Path('/proc/sys/kernel/random/boot_id').read_text().strip()=='aa98e2e3-80ae-40d2-86a7-9ac7f46c56f3','boot changed')
        if sys.argv[1:] == ['hover']:
            (ROOT/'active_hover.once').touch(exist_ok=False)
            hover()
        else:look('check')
    except Exception as exc:
        record('interrupted',why=str(exc)[:300])
        raise
    finally:r.close()
