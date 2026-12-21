from x2robot.sdk import RobotModeParam,RobotWorkMode
def startcheck():
 guard();bus()
 assert r.system.get_static_info(timeout=2).device_sn=='CONFIGURE_DEVICE_IDENTITY'
 read=obs();j=read['joints']
 assert all(abs(j[k]-v)<.005 for k,v in expected.items())
 assert abs(read['lift_m']-.5)<.002 and all(abs(j[k+'_arm_gripper'])<.02 for k in ('left','right'))
 assert min(counts.values())>10
 guard()
startcheck()
log('mode_request')
reply=r.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.SDK),timeout=5)
log('mode_reply',reply=str(reply))
if not reply.is_success:raise RuntimeError('mode refused')
time.sleep(.25);startcheck()
log('home_request')
try:
 reply=r.robot_control.homing(timeout=20)
 log('home_reply',reply=str(reply))
 if not reply.is_success:raise RuntimeError('home refused')
 stable=0
 for _ in range(60):
  guard();m=obs();log('feedback',readback=m)
  stable=stable+1 if max(abs(v) for k,v in m['joints'].items() if '_arm_joint' in k)<.06 else 0
  if stable>=3:break
  time.sleep(.12)
 if stable<3:raise RuntimeError('home unsettled')
finally:
 log('post_home_read',readback=obs(),fault=str(h.fault))
