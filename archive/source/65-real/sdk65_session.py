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
    """Read-only snapshot check. Mode recovery belongs to the guarded executor."""
    if restore:
        raise RuntimeError('legacy restore disabled: use verified post-home transition')
    joint=Mode.MANIPULATOR_JOINT_POSITIONS
    first=stationary(r)
    time.sleep(.3)
    require(np.max(abs(first-stationary(r)))<.004,'motion before verify')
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
    raise SystemExit("No standalone SDK session. Use the existing session owner.")
