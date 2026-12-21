from pathlib import Path
p=Path(__file__).parent
loop=(p/'loop85.py').read_text()
loop=loop.replace("names=['left", "opened=False\nnames=['left")
loop=loop.replace("and all(abs(j[k+'_arm_gripper'])<.02 for k in ('left','right'))","and abs(j['right_arm_gripper'])<.02 and ((.68<j['left_arm_gripper']<.82) if opened else abs(j['left_arm_gripper'])<.02)")
loop=loop.replace(" elif op=='left':",""" elif op=='open_left':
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
 elif op=='left':
  assert opened""")
(p/'loop85_open.py').write_text(loop)
s=(p/'return_owner85.py').read_text().replace('040904','041938').replace("src('loop85.py').replace('gap/.002','gap/.00135').replace('time.sleep(.25);guard()','time.sleep(.55);guard()')","src('loop85_open.py')")
s=s[:s.index('home=src')]+s[s.index("loop=loop.replace(' log("):]
s=s.replace('loop=loop.replace(" elif op==\'left\':",block+" elif op==\'left\':")','')
(p/'owner85_open.py').write_text(s)
