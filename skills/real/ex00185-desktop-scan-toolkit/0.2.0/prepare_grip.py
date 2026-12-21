from pathlib import Path
p=Path(__file__).parent
s=(p/'owner85_resume.py').read_text().replace('042653','045217')
loop=(p/'loop85_open.py').read_text()
op=""" elif op=='close_left':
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
"""
loop=loop.replace(" elif op=='left':",op+" elif op=='left':")
loop=loop.replace(" elif op=='open_left':"," elif op=='open_left_disabled' and False:")
(p/'loop85_grip.py').write_text(loop)
s=s.replace('loop85_open.py','loop85_grip.py')
(p/'owner85_grip.py').write_text(s)
