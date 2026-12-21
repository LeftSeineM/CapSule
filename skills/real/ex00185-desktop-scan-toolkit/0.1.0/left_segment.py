from x2robot.sdk import JointPositions,ManipulatorControlMode
def verify():
 guard();bus()
 assert r.system.get_static_info(timeout=2).device_sn=='CONFIGURE_DEVICE_IDENTITY'
 j=obs()['joints']
 assert all(abs(j[k]-v)<.005 for k,v in expected.items()),'start mismatch'
 assert abs(j['lift_joint']-.5)<.002 and all(abs(j[k+'_arm_gripper'])<.02 for k in ('left','right'))
 assert r.robot_control.get_manipulator_control_mode(timeout=2).mode==ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS,'not joint mode'
 guard()
verify()
def readfollow(row):
 state=obs();j=state['joints']
 err=max(abs(j[k]-v) for k,v in zip(names,row))
 log('feedback',readback=state,err=err)
 assert err<.05 and all(abs(j[k]-v)<.008 for k,v in expected.items() if k not in names),'following mismatch'
 guard()
 return err
try:
 log('arm_start',target=rows[-1])
 for idx,row in enumerate(rows):
  tick=time.monotonic();guard()
  reply=r.left_arm.set_joint_positions(JointPositions(positions=row),timeout=.6)
  if not reply.is_success:raise RuntimeError(str(reply))
  if idx%3==0:readfollow(row)
  time.sleep(max(0,.025-(time.monotonic()-tick)))
 log('arm_end')
 time.sleep(.2)
 assert readfollow(rows[-1])<.02,'endpoint'
 bus()
finally:
 log('post_read',readback=obs(),fault=str(h.fault))
