import threading,traceback
root=Path.home()/'cap_runs'/take
root.mkdir(mode=0o700)
def log(event,**kw):
 row=json.dumps(dict(event=event,wall=time.time(),**kw),allow_nan=False)
 with (root/'events.jsonl').open('a') as f:f.write(row+'\n')
 print(row,flush=True)
last={};errors=[];threads=[];done=threading.Event();counts={}
def cam(n,fn):
 try:
  stream=fn()
  with (root/(n+'.mjpg')).open('xb') as f,(root/(n+'.jsonl')).open('x') as g:
   for m in stream:
    if done.is_set():break
    b=bytes(m.data);ts=m.header.stamp;stamp=ts.sec+ts.nanosec*1e-9
    assert b.startswith(b'\xff\xd8') and b.rstrip(b'\x00').endswith(b'\xff\xd9') and 0<=time.time()-stamp<.5
    assert stamp>last.get(n,0)
    g.write(json.dumps([stamp,f.tell(),len(b)])+'\n');f.write(b)
    last[n]=stamp;counts[n]=counts.get(n,0)+1
    (root/(n+'.jpg')).write_bytes(b)
  stream.close()
 except Exception as e:errors.append([n,repr(e)])
def can():
 try:
  with (root/'can.log').open('x') as f:
   for l in canproc.stdout:
    if done.is_set():break
    f.write(l);tm,dev,payload=l.split();last[payload.split('#')[0]]=float(tm[1:-1])
 except Exception as e:errors.append(['can',repr(e)])
def bus():
 import re
 b=subprocess.check_output(['ip','-details','-statistics','link','show','can3'],text=True,timeout=2)
 assert 'ERROR-ACTIVE (berr-counter tx 0 rx 0)' in b and all(not any(map(int,l.split()[2:5])) for l in re.findall(r'(?:RX|TX):.*\n([^\n]+)',b)),b
def guard():
 h.check()
 if errors:raise RuntimeError(str(errors))
 for n in ['head','left','right','181','281','701']:
  if not 0<=time.time()-last.get(n,0)<(.12 if n in ('181','281') else .25 if n=='701' else .45):raise RuntimeError('stale '+n)
bus()
h=Health(monitor,root/'ros.jsonl')
canproc=subprocess.Popen(['stdbuf','-oL','candump','-L','can3,181:7FF,281:7FF,701:7FF'],stdout=subprocess.PIPE,text=True)
try:
 for fn,args in [(can,()),(cam,('head',r.head_camera.get_rgb_video_stream)),(cam,('left',r.left_arm_camera.get_video_stream)),(cam,('right',r.right_arm_camera.get_video_stream))]:
  th=threading.Thread(target=fn,args=args,daemon=True);th.start();threads.append(th)
 h.ready();guard();bus()
 before=obs();log('before',readback=before,counts=counts,health=h.check(),dynamic=str(r.system.get_dynamic_info(timeout=2))[:500],mode=str(r.robot_control.get_manipulator_control_mode(timeout=2).mode))
 for _ in range(10):time.sleep(.05);guard()
 # STAGE
 guard();log('after',readback=obs(),health=h.check())
except Exception as e:
 log('error',detail=str(e)[:500],cams=errors,seen=list(last));raise
finally:
 time.sleep(.4);done.set();canproc.terminate()
 for th in threads:th.join(1)
 h.process.terminate();h.thread.join(1)
 log('sealed',counts=counts,errors=errors,alive=[th.name for th in threads if th.is_alive()],health_fault=str(h.fault))

