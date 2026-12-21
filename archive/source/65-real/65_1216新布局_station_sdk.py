"""One-owner post-only adapter. No homing or controller recovery operations."""
import sol65_init_entry as e,init65,sys,time,json,uuid,hashlib,threading,math,base64
from pathlib import Path
from types import SimpleNamespace
import x2robot,film_readonly as film
from x2robot import sdk
from sdk65_lean import LeanRobot
import numpy as np
film.Path=Path;film.time=time;film.json=json;film.hashlib=hashlib;film.serial=e.SERIAL
side=sys.argv[1];assert side in ('left','right');idx=int(side=='right');session=uuid.uuid4().hex

def emit(**d):print('SOL_PACKET '+json.dumps(dict(session=session,**d),allow_nan=False,default=lambda x:x.tolist()),flush=True)
def ensure(ok,why):
 if not ok:raise RuntimeError(why)
def main():
 e.verify_host_identity();e.assert_sdk_unoccupied(e.inspect_sdk_occupancy());lock=e.acquire_owner_lock();r=take=mon=log=None;done=threading.Event(); seq=0
 try:
  e.assert_sdk_unoccupied(e.inspect_sdk_occupancy());r=x2robot.connect(e.SDK_URI,model=e.SDK_MODEL);init65._assert_serial(r)
  take=film.Film(r,session);folder=take.root;log=e.ReceiptLog(folder/'station.jsonl');mon,temps=e.start_passive_health(folder)
  owner=SimpleNamespace(client=r,session=session,base=folder)
  lean=LeanRobot(owner,root=folder,auto_record=False)
  mode=sdk.ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS
  def check():
   mon.check();ensure(take.status()['healthy'],'camera recording unavailable')
   ensure(time.time()-take.started<90,'end recording window')
   ensure(init65._assert_serial(r)==e.SERIAL,'identity')
   s=lean.state_payload();ensure(abs(s['lift_m']-.5)<.004 and abs(s['head_pitch_rad']-.179474)<.003 and abs(s['head_yaw_rad'])<.003,'work calibration changed')
   ensure(abs(r.lift.get_lift_position(timeout=1).position-s['lift_m'])<.004,'lift disagreement')
   return s
  def veto():
   while not done.wait(.04):
    try:
     mon.check();ensure(take.status()['healthy'],'camera stream unavailable')
    except Exception:
     lean.stop();return
  s=check();time.sleep(.2);s2=check();ensure(np.max(np.abs(np.subtract(s['q'],s2['q'])))<.008,'not stationary')
  log('start',serial=e.SERIAL,session=session,side=side,state=s2,temperature=temps,diagnostics=e.structured_native_diagnostics(take.diag))
  def feedback():
   a=check();return dict(state=a,serial=e.SERIAL,busy=lean.busy,closed=lean.closed,recording=e._short_recording_status(take),temps=mon.check())
  emit(ok=True,**feedback());threading.Thread(target=veto,daemon=True).start()
  for line in sys.stdin:
   seq+=1;msg=json.loads(line);ensure(msg['session']==session and msg['seq']==seq,'session mismatch');op=msg['op'];data={}
   if op=='observe':
    s=check();meta=e.capture_frames(r,folder,'s%03d'%seq);end=check();ensure(np.max(abs(np.subtract(s['q'],end['q'])))<.008,'camera motion')
    log('frames',seq=seq,meta=meta,state=end)
    for k,item in meta.items():item.update(source='sdk',base64=base64.b64encode((folder/item['file']).read_bytes()).decode())
    data=dict(frames=meta,errors={})
   elif op=='execute':
    cmd=msg['command'];s=check();ensure(cmd['side']==side and cmd['kind'] in ('segment','grip'),'unsupported operation')
    ensure(max(abs(np.subtract(s['q'],msg['expected']['q'])))<.006 and max(abs(np.subtract(s['grips'],msg['expected']['grips'])))<.01,'start changed')
    if cmd['kind']=='grip':ensure(cmd['radians'] in (.24,.40,.79),'unrecognized grip')
    else:
     path=np.asarray(cmd['path']);ensure(path.shape[1:]==(2,6) and np.max(abs(path[0].flatten()-s['q']))<.006 and cmd['speed']<=.62,'unchecked segment')
     ensure(np.max(np.abs(path[:,1-idx]-np.array(s['q']).reshape(2,6)[1-idx]))<.006,'inactive arm changed')
    ensure(r.robot_control.get_manipulator_control_mode(timeout=1).mode==mode,'joint mode inactive')
    log('request',seq=seq,command=cmd);check()
    if not lean.control_ready:
     lean._ensure_control();check();ensure(r.robot_control.get_manipulator_control_mode(timeout=1).mode==mode,'mode activation failed')
    reply=lean.execute(cmd);log('receipt',seq=seq,reply=reply);emit(seq=seq,**{k:v for k,v in reply.items() if k!='session'})
    if not reply.get('ok'):break
    continue
   elif op!='status':raise ValueError('unknown request')
   emit(seq=seq,ok=True,**data,**feedback())
 except Exception as exc:
  if log:log('blocked',error=repr(exc))
  emit(ok=False,seq=seq,reason=repr(exc))
 finally:
  done.set();e.stop_passive_health(mon)
  if log:log.close()
  if take:
   result=take.finish();e.write_manifest(take.root,dict(session=session,serial=e.SERIAL,side=side));emit(sealed=result['stopped'] and not result['errors'],frames=result['frames'])
  if r:r.close()
  e.release_owner_lock(lock)
if __name__=='__main__':main()
