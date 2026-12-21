"""EX001 first-support stages. No standalone movement or saved-plan CLI."""
import json
import time
import numpy as np
from robot import LIMIT
from sdk_checks import stationary_tf
from sdk65_session import SERIAL, Mode, require
from x2robot.sdk import GripperPosition, JointPositions
from guarded_tower_executor import GuardedTowerExecutor


def bind_trial(client, take, read_controller_log, idle_right):
    """Use an already-open session and active recording. Returns a locked executor."""
    if take.client is not client or not take.healthy():
        raise RuntimeError('current SDK session must own the running take')
    post = _Stages(client, take, idle_right)
    return GuardedTowerExecutor.with_sdk65_post(post, read_controller_log)


class _Stages:
    stationary_tf = staticmethod(stationary_tf)
    def __init__(self, client, take, idle_right):
        self.r = client
        self.root = take.root
        self.check_rec = take.healthy
        self.idle_right = np.array(idle_right, dtype=float, copy=True)
        require(self.idle_right.shape == (6,) and np.isfinite(self.idle_right).all()
                and np.max(abs(self.idle_right)) < .04, 'missing verified idle pose')

    def record(self,name,**args):
        line=json.dumps(dict(ts=time.time(),event=name,**args))
        with (self.root/'stage.jsonl').open('a') as f:print(line,file=f)
        print(line,flush=True)
    def check(self):
        require(self.r.system.get_static_info(timeout=2).device_sn==SERIAL and self.check_rec(),'identity or recording')
        require(self.r.robot_control.get_manipulator_control_mode(timeout=2).mode==Mode.MANIPULATOR_JOINT_POSITIONS,'joint mode')
        require(abs(self.r.lift.get_lift_position(timeout=2).position-.5)<.002,'lift changed')
    def state(self):
        a=self.r.state.get_all_joint_states(timeout=1)
        j=dict(zip(a.name,a.position,strict=True))
        q=np.array([[j[f'{s}_arm_joint{i}'] for i in range(1,7)] for s in ['left','right']])
        g=j['left_arm_gripper']
        require(np.isfinite(q).all() and np.isfinite(g) and np.max(abs(q[1]-self.idle_right))<.023,'stationary right arm')
        require(abs(j['lift_joint']-.5)<.002 and abs(j['head_pitch_joint']-.179)<.003 and abs(j['head_yaw_joint'])<.003,'base or camera shifted')
        return q[0],g
    def look(self,tag):
        self.check()
        for name,fn in [('head',self.r.head_camera.get_rgb_image),('left',self.r.left_arm_camera.get_raw_image),('right',self.r.right_arm_camera.get_raw_image)]:
            m=fn(timeout=2)
            require(0<=time.time()-m.header.stamp.sec-m.header.stamp.nanosec*1e-9<.30,'image out of date')
            (self.root/(tag+'_'+name+'.jpg')).write_bytes(m.data)
        q,g=self.state()
        self.record(tag,q=q.tolist(),g=g)
    def grip(self,target,low,hi):
        self.check()
        answer=self.r.left_gripper.set_position(GripperPosition(position=target),timeout=3)
        require(answer.is_success,'jaw rejected')
        prev=None
        for i in range(24):
            time.sleep(.12)
            _,g=self.state()
            if low<=g<=hi and prev is not None and abs(prev-g)<.004:
                self.record('grip',actual=g,target=target)
                return g
            prev=g
        raise RuntimeError('grip not accepted '+str(g))
    def segment(self,a,b,speed,grange):
        a,b=np.asarray(a),np.asarray(b)
        require(a.shape==b.shape==(2,6) and np.isfinite([a,b]).all(),'two complete joint arrays required')
        require(np.max(abs(a[1]-self.idle_right))<.023 and np.max(abs(b[1]-self.idle_right))<.023,'right-arm request on left-only stage')
        a,b=a[0],b[0]
        self.check()
        require(np.max(abs(self.state()[0]-a))<.035,'start')
        require(np.all(b>LIMIT[0]+.03) and np.all(b<LIMIT[1]-.03),'limits')
        require(np.isfinite(speed) and 0<speed<=.30,"invalid segment speed")
        ticks=int(np.ceil(max(.85,1.875*np.max(abs(b-a))/speed)/.035))
        prev=a
        for i in range(ticks+1):
            t=time.monotonic()
            if i%4==0:
                q,g=self.state()
                require(np.max(abs(q-prev))<.085,'joint tracking')
                require(grange[0]<=g<=grange[1],'grip feedback')
                require(self.check_rec(),'camera recording')
            x=i/ticks
            prev=a+(b-a)*x**3*(10+x*(-15+6*x))
            reply=self.r.left_arm.set_joint_positions(JointPositions(positions=prev.tolist()),timeout=.6)
            require(reply.is_success,'joint command rejected')
            require(time.monotonic()-t<.25,'reply delayed')
            time.sleep(max(.0,.035-(time.monotonic()-t)))
        time.sleep(.4)
        q,g=self.state()
        self.record('endpoint',q=q.tolist(),g=g,residual=float(np.max(abs(q-b))))
        require(np.max(abs(q-b))<.035 and grange[0]<=g<=grange[1],'endpoint or grip')

if __name__=='__main__':
    raise SystemExit('No standalone control. A fresh verified session is required.')
