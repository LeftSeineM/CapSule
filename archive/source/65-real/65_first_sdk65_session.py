import json, time, os
from pathlib import Path
import numpy as np
from x2robot.sdk import ManipulatorControlMode as Mode,ManipulatorControlModeParam
from sdk_checks import stationary_tf,read_stationary,Readback,inspect_stage
import x2robot
ROOT=Path(__file__).resolve().parent.parent
SERIAL='CONFIGURE_DEVICE_SERIAL'
def check_rec():
    if (ROOT/'finish.request').exists() or (ROOT/'stream_capture_summary.json').exists():return False
    for name in ('head','left_arm','right_arm'):
        with (ROOT/'sdk_camera_originals'/(name+'_rgb_stream_timestamps.jsonl')).open('rb') as f:
            f.seek(-512,2)
            last=json.loads(f.read().splitlines()[-1])
            if not 0<=time.time()-last['wall']<.95:return False
    return True
def require(ok,msg):
    if not ok:raise RuntimeError(msg)
def stationary(r):
    require(r.system.get_static_info(timeout=3).device_sn==SERIAL,'serial')
    require(check_rec(),'recording')
    t,angles,err=stationary_tf(r)
    z=r.lift.get_lift_position(timeout=2).position
    require(abs(z-.50)<.002 and max(map(abs,angles.values()))<.04,'not stationary at home')
    return np.array([z]+[angles[k] for k in sorted(angles)])
def run(r,restore=False):
    joint=Mode.MANIPULATOR_JOINT_POSITIONS
    first=stationary(r)
    time.sleep(.3)
    require(np.max(abs(first-stationary(r)))<.004,'motion before verify')
    try: mode=r.robot_control.get_manipulator_control_mode(timeout=2).mode
    except Exception as ex:
        if not restore or getattr(ex,'details',lambda:None)()!='Control mode is not set':raise
        require(Path('/proc/sys/kernel/random/boot_id').read_text().strip()=='aa98e2e3-80ae-40d2-86a7-9ac7f46c56f3','different boot')
        from x2robot.sdk import RobotModeParam,RobotWorkMode
        with (ROOT/'sdk_rebind_once.jsonl').open('x') as f:
            print(json.dumps(dict(before=first.tolist(),ts=time.time(),serial=SERIAL)),file=f,flush=True)
            work=r.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.SDK),timeout=5)
            print(json.dumps(work.to_dict()),file=f,flush=True)
            require(work.is_success,'SDK work mode rejected')
            time.sleep(.5)
            require(np.max(abs(first-stationary(r)))<.004,'changed after work mode')
            result=r.robot_control.set_manipulator_control_mode(ManipulatorControlModeParam(mode=joint),timeout=5)
            print(json.dumps(result.to_dict()),file=f,flush=True)
            require(result.is_success,'SDK mode rejected')
        mode=r.robot_control.get_manipulator_control_mode(timeout=2).mode
    require(mode==joint,'unexpected mode')
    gate=Readback()
    meta=json.loads(Path(__file__).with_name('meta.json').read_bytes())
    for i in range(6):
        delta=np.max(abs(first-stationary(r)))
        require(delta<.004,'position change')
        p,ts=read_stationary(r,meta,check_rec,gate)
        age=time.time()-min(ts.values())
        z,items=inspect_stage(p,'opening')
        print(json.dumps(dict(i=i,serial=SERIAL,ts=time.time(),mode=str(mode),delta=delta,age=age,skew=max(ts.values())-min(ts.values()),tf_error=p['tf_encoder_max_error_rad'],table=z,kinds=[o['kind'] for o in items])),flush=True)
if __name__=='__main__':
    import sys
    r=x2robot.connect('x2://127.0.0.1:50051',model='quanta_x1')
    try:run(r,sys.argv[1:]==['--restore-existing-joint-mode'])
    finally:r.close()
