"""Private SDK child of the one-shot board runner. Only the fixed sequence below."""
import sol65_init_entry as e,init65,sys,time,json,uuid,hashlib,threading,math,base64
from pathlib import Path
from types import SimpleNamespace
import x2robot,film26 as film
from x2robot import sdk
from sdk65_lean import LeanRobot, LIMITS as PROJECT_LIMITS, ORDER
import numpy as np
film.Path=Path;film.time=time;film.json=json;film.hashlib=hashlib;film.serial=e.SERIAL
side=sys.argv[1];assert side=='both';idx=int(side=='right');session=uuid.uuid4().hex
_PROJECT_LIMITS=np.array(PROJECT_LIMITS,dtype=float,copy=True)
VENDOR_LIMITS=np.stack([np.tile(_PROJECT_LIMITS[0],2),np.tile(_PROJECT_LIMITS[1],2)])
VENDOR_LIMITS[0,11]=-1.755
VENDOR_LIMITS[1,11]=1.755
PROJECT_MARGIN=0.001
RIGHT_JOINT6_MARGIN=0.010
VENDOR_SAFE_LOW=VENDOR_LIMITS[0]+PROJECT_MARGIN
VENDOR_SAFE_HIGH=VENDOR_LIMITS[1]-PROJECT_MARGIN
VENDOR_SAFE_LOW[11]=-1.755+RIGHT_JOINT6_MARGIN
VENDOR_SAFE_HIGH[11]=1.755-RIGHT_JOINT6_MARGIN
VENDOR_SAFE_LOW[5],VENDOR_SAFE_HIGH[5]=-1.745,1.745

def emit(**d):print('SOL_PACKET '+json.dumps(dict(session=session,**d),allow_nan=False,default=lambda x:x.tolist()),flush=True)
def ensure(ok,why):
 if not ok:raise RuntimeError(why)
def check_vendor_targets(path,label):
 rows=np.asarray(path,dtype=float).reshape(-1,12)
 ensure(np.isfinite(rows).all(),'invalid target')
 for row_index,row in enumerate(rows):
  for axis,value in enumerate(row):
   if value<VENDOR_SAFE_LOW[axis] or value>VENDOR_SAFE_HIGH[axis]:
    arm=('left','right')[axis//6];joint=axis%6+1
    raise RuntimeError(f"{label} row {row_index} {arm} joint{joint}={value:.6f} outside vendor-safe [{VENDOR_SAFE_LOW[axis]:.3f},{VENDOR_SAFE_HIGH[axis]:.3f}]")
class Guarded(LeanRobot):
 def _read_state(self,timeout=.8):
  # Retain the native feedback from the same read used by the motion monitor.
  msg=self.client.state.get_all_joint_states(timeout=timeout)
  values=dict(zip(msg.name,msg.position,strict=True))
  ensure(all(k in values for k in ORDER),'incomplete joint feedback')
  q=np.array([values[k] for k in ORDER[:12]],dtype=float)
  grips=np.array([values[k] for k in ORDER[12:14]],dtype=float)
  ensure(np.isfinite(q).all() and np.isfinite(grips).all(),'invalid joint feedback')
  extra={}
  for field in ('effort','velocity'):
   raw=getattr(msg,field,())
   data=dict(zip(msg.name,raw)) if len(raw)==len(msg.name) else {}
   extra[field]=[float(data[k]) if k in data and math.isfinite(data[k]) else None for k in ORDER[:14]]
  self._journal('joint_feedback',busy=self.busy,order=ORDER[:14],positions=[*q.tolist(),*grips.tolist()],**extra)
  return q,grips,values
 def _send_arm_targets(self,sdk,arm_names,row):
  self.guard();check_vendor_targets(row,'interpolated')
  super()._send_arm_targets(sdk,arm_names,row)
 def _execute_grip(self,command):
  self.guard()
  return super()._execute_grip(command)

def main():
 e.verify_host_identity();e.assert_sdk_unoccupied(e.inspect_sdk_occupancy());lock=e.acquire_owner_lock();r=take=mon=log=None;done=threading.Event(); seq=0
 try:
  e.assert_sdk_unoccupied(e.inspect_sdk_occupancy());r=x2robot.connect(e.SDK_URI,model=e.SDK_MODEL);init65._assert_serial(r)
  take=film.Film(r,session);folder=take.root;log=e.ReceiptLog(folder/'station.jsonl');mon,temps=e.start_passive_health(folder)
  owner=SimpleNamespace(client=r,session=session,base=folder)
  lean=Guarded(owner,root=folder,auto_record=False)
  fault=threading.Event();phase='approach';seen=0;stamp=0;last={};closed_at=None
  def guard():
   ensure(not fault.is_set() and not lean.stop_event.is_set(),'latched veto')
   mon.check();ensure(take.status()['healthy'],'recording unavailable')
  lean.guard=guard
  mode=sdk.ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS
  def check():
   guard()
   film.check_space(folder)
   ensure(init65._assert_serial(r)==e.SERIAL,'identity')
   s=lean.state_payload();ensure(abs(s['lift_m']-.5)<.004 and abs(s['head_pitch_rad']-.179474)<.003 and abs(s['head_yaw_rad'])<.003,'work calibration changed')
   ensure(abs(r.lift.get_lift_position(timeout=1).position-s['lift_m'])<.004,'lift disagreement')
   return s
  def veto():
   while not done.wait(.04):
    try:
     mon.check();ensure(take.status()['healthy'],'camera stream unavailable')
    except Exception:
     fault.set();lean.stop();return
  s=check();time.sleep(.2);s2=check();ensure(np.max(np.abs(np.subtract(s['q'],s2['q'])))<.008,'not stationary')
  log('start',serial=e.SERIAL,session=session,side=side,state=s2,temperature=temps,diagnostics=e.structured_native_diagnostics(take.diag))
  def feedback():
   a=check();return dict(state=a,serial=e.SERIAL,busy=lean.busy,closed=lean.closed,recording=e._short_recording_status(take),temps=mon.check())
  emit(ok=True,**feedback());threading.Thread(target=veto,daemon=True).start()
  for line in sys.stdin:
   seq+=1;msg=json.loads(line);ensure(msg['session']==session and msg['seq']==seq,'session mismatch');op=msg['op'];data={}
   if op=='observe':
    s=check();meta=e.capture_frames(r,folder,'s%03d'%seq);end=check();ensure(np.max(abs(np.subtract(s['q'],end['q'])))<.008,'camera motion')
    ts={k:meta[k]['stamp_s'] for k in ('left','right','head','depth')}
    ensure(all(t>last.get(k,0) and -.05<time.time()-t<.65 for k,t in ts.items()) and max(ts.values())-min(ts.values())<.32,'stale image')
    stamp=min(ts.values());last=ts;seen+=1
    log('frames',seq=seq,meta=meta,state=end)
    for k,item in meta.items():item.update(source='sdk',base64=base64.b64encode((folder/item['file']).read_bytes()).decode())
    data=dict(frames=meta,errors={})
   elif op=='execute':
    cmd=msg['command'];s=check();stage=cmd['stage'];ensure(cmd['side']==side and seen and time.time()-stamp<2.5,'missing fresh observation')
    ensure(stage in {'approach':('servo','down','close'),'closed':('lift','open'),'up':('return','rise'),'back':('open',),'high':('cross','reverse_rise'),'above':('seat','reverse_cross'),'seated':('unload','reverse_seat'),'partial':('release',),'released':('withdraw',),'done':()}[phase],'stage order')
    film.check_space(folder,2 if phase=='approach' else 1)
    ensure(max(abs(np.subtract(s['q'],msg['expected']['q'])))<.006 and max(abs(np.subtract(s['grips'],msg['expected']['grips'])))<.01,'start changed')
    check_vendor_targets(s['q'],'actual')
    if phase=='approach':ensure(all(.68<g<.82 for g in s['grips']),'not open')
    if stage in ('close','open'):
     ensure(seen>=2 and cmd['kind']=='grip' and cmd['radians']==(.42 if stage=='close' else .77),'grip protocol')
     if stage=='close':closed_at=s['q']
     else:ensure(np.max(abs(np.subtract(s['q'],closed_at)))<.014,'not returned')
    elif stage in ('unload','release'):
     ensure(seen>=2 and cmd['kind']=='grip' and cmd['radians']==(.56 if stage=='unload' else .77),'unload target')
     ensure(all(.444<g<(.56 if stage=='unload' else .63) for g in s['grips']),'load not stable')
     ensure(cmd['observed_ends']==2 and cmd['support_frames']>=2,'insufficient support')
    elif stage in ('rise','cross','seat','reverse_seat','reverse_cross','reverse_rise','withdraw'):
     path=np.asarray(cmd['path']);ensure(path.ndim==3 and path.shape[1:]==(2,6) and 2<=len(path)<=15 and np.max(abs(path[0].flatten()-s['q']))<.004,'bad start')
     check_vendor_targets(path,'transfer');ensure(np.max(abs(np.diff(path,axis=0)))<.24,'jump')
     if stage=='withdraw':
      ensure(cmd['kind']=='segment' and cmd['speed']<=.15 and cmd['trim_rounds']==0 and all(.68<g<.82 for g in s['grips']),'withdraw guard')
     else:
      ensure(cmd['kind']=='paired' and .012<=cmd['speed_mps']<=.055 and all(.444<=cmd['grip'][0]<g<cmd['grip'][1]<=.56 for g in s['grips']),'paired hold')
    else:
     path=np.asarray(cmd['path']);ensure(cmd['kind']=='segment' and path.shape==(2,2,6) and np.max(abs(path[0].flatten()-s['q']))<.004 and cmd['speed']<=.12 and cmd['trim_rounds']==0,'unchecked segment')
     ensure(np.max(abs(path[1]-path[0]))<.095,'step bound');check_vendor_targets(path,'requested path')
     if stage in ('lift','return'):
      ensure(all(.444<g<.56 for g in s['grips']) and cmd['grip']==[.444,.56],'hold')
      if stage=='return':ensure(np.max(abs(path[-1].flatten()-closed_at))<.006,'return target')
    seen=0
    ensure(r.robot_control.get_manipulator_control_mode(timeout=1).mode==mode,'joint mode inactive')
    log('request',seq=seq,command=cmd);check()
    if not lean.control_ready:
     lean._ensure_control();check();ensure(r.robot_control.get_manipulator_control_mode(timeout=1).mode==mode,'mode activation failed')
    actual=check();ensure(np.max(abs(np.subtract(actual['q'],s['q'])))<.004 and np.max(abs(np.subtract(actual['grips'],s['grips'])))<.01,'start drift')
    reply=lean.execute(cmd);log('receipt',seq=seq,reply=reply);emit(seq=seq,**{k:v for k,v in reply.items() if k!='session'})
    if not reply.get('ok') or reply.get('outcome') not in ('done','settled'):break
    phase={'close':'closed','lift':'up','return':'back','open':'done','rise':'high','cross':'above','seat':'seated','reverse_seat':'above','reverse_cross':'high','reverse_rise':'up','unload':'partial','release':'released','withdraw':'done'}.get(stage,phase)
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
