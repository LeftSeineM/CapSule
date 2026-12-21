import sys,select,math,shutil
from x2robot.sdk import JointPositions
opened=False
names=['left_arm_joint'+str(i) for i in range(1,7)]
def safety():
 guard();bus()
 assert r.system.get_static_info(timeout=2).device_sn=='CONFIGURE_DEVICE_IDENTITY'
 ss=subprocess.check_output(['ss','-Htnp','state','established','dport = :50051'],text=True)
 assert ss.strip() and all('pid='+str(os.getpid())+',' in line for line in ss.splitlines()),'SDK peer changed'
 assert not subprocess.check_output(['ss','-Hltn','sport = :8770']).strip()
 assert shutil.disk_usage(root).free>10*1024**3
 guard()
def checkstate(ref,tol=.005):
 j=obs()['joints']
 assert all(abs(j[k]-v)<tol for k,v in ref.items()),'state changed'
 assert abs(j['lift_joint']-.5)<.002 and abs(j['right_arm_gripper'])<.02 and ((.68<j['left_arm_gripper']<.82) if opened else abs(j['left_arm_gripper'])<.02)
 return j
def snapshot(i):
 time.sleep(.28)
 guard()
 for n in ('head','left','right'):
  data,ts=latest[n]
  (root/(str(i)+n+'.jpg')).write_bytes(data)
 log('sample',seq=i,state=obs(),counts=counts,stamps=dict(last),fault=str(h.fault))
def move(ref,target):
 safety();j=checkstate(ref)
 assert r.robot_control.get_manipulator_control_mode(timeout=2).mode==ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS
 start=[j[n] for n in names]
 gap=max(abs(a-b) for a,b in zip(target,start))
 assert len(target)==6 and .01<gap<=.24 and all(math.isfinite(v) for v in target)
 assert all(l<v<u for l,v,u in zip([-.02,0,-2.1,-.02,-.15,-.02],target,[.3,2.2,0,1.1,.05,.25]))
 steps=max(40,math.ceil(gap/.002))
 log('begin',start=start,target=target,steps=steps)
 for k in range(steps+1):
  tick=time.monotonic();guard();x=k/steps;w=x**3*(10-15*x+6*x*x)
  row=[a+w*(b-a) for a,b in zip(start,target)]
  reply=r.left_arm.set_joint_positions(JointPositions(positions=row),timeout=.6)
  if not reply.is_success:raise RuntimeError(str(reply))
  if k%3==0 or k==steps:
   m=obs();v=m['joints'];err=max(abs(v[n]-x) for n,x in zip(names,row))
   log('feedback',index=k,error=err,state=m)
   assert err<.05 and all(abs(v[n]-j[n])<.008 for n in j if n not in names),'follow mismatch'
   guard()
  time.sleep(max(0,.025-(time.monotonic()-tick)))
 time.sleep(.25);guard()
 m=obs();err=max(abs(m['joints'][n]-x) for n,x in zip(names,target))
 log('end',error=err,state=m)
 assert err<min(.02,.35*gap),'insufficient travel'
safety();checkstate(initial)
activated=False
snapshot(0)
idx=1
while True:
 guard()
 if not select.select([sys.stdin],[],[],.05)[0]:continue
 line=sys.stdin.readline()
 if not line:break
 packet=json.loads(line)
 assert packet['take']==take and packet['seq']==idx
 op=packet['op']
 if op=='finish':break
 safety()
 if op=='activate':
  assert not activated
  checkstate(initial)
  log('mode_start')
  enable_session(r,safety)
  activated=True
  log('mode_confirmed',mode=str(r.robot_control.get_manipulator_control_mode(timeout=1).mode))
 elif op=='open_left_disabled' and False:
  from x2robot.sdk import GripperPosition
  assert activated and not opened
  j=checkstate(packet['ref'])
  assert max(abs(j[k]) for k in names)<.05
  assert r.robot_control.get_manipulator_control_mode(timeout=2).mode==ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS
  guard();log('open_start')
  reply=r.left_gripper.set_position(GripperPosition(position=.79),timeout=3)
  if not reply.is_success:raise RuntimeError(str(reply))
  readings=[]
  for _ in range(20):
   time.sleep(.12);guard();v=obs()['joints'];readings.append(v['left_arm_gripper'])
   assert all(abs(j[k]-v[k])<.008 for k in j if k!='left_arm_gripper')
   if len(readings)>=4 and min(readings[-3:])>.68 and max(readings[-3:])-min(readings[-3:])<.003:break
  log('open_readback',values=readings)
  assert .68<readings[-1]<.82 and max(readings[-3:])-min(readings[-3:])<.003
  opened=True
 elif op=='close_left':
  from x2robot.sdk import GripperPosition
  assert activated and opened
  j=checkstate(packet['ref'])
  assert packet['target']==.24
  assert r.robot_control.get_manipulator_control_mode(timeout=2).mode==ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS
  guard();log('close_start')
  reply=r.left_gripper.set_position(GripperPosition(position=.24),timeout=3)
  if not reply.is_success:raise RuntimeError(str(reply))
  opened=False
  readings=[]
  for _ in range(16):
   time.sleep(.1);guard();v=obs()['joints'];readings.append(v['left_arm_gripper'])
   assert all(abs(j[k]-v[k])<.008 for k in j if k!='left_arm_gripper')
   if len(readings)>=5 and max(readings[-3:])-min(readings[-3:])<.003:break
  log('close_readback',values=readings)
 elif op=='left':
  assert opened
  assert activated
  move(packet['ref'],packet['target'])
 else:assert op=='observe'
 snapshot(idx);idx+=1
