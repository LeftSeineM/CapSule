from pathlib import Path
p=Path(__file__).parent
src=(p/'home_once85.py').read_text()
stage=(p/'native_home85.py').read_text().replace('r.robot_control.homing(timeout=20)','r.left_arm.reset(timeout=20)').replace('home_request','left_reset_request').replace('home_reply','left_reset_reply')
stage=stage.replace("time.sleep(.25);startcheck()", """time.sleep(.35)
guard();bus()
j=obs()['joints']
assert all(abs(j[k]-v)<.005 for k,v in expected.items() if 'gripper' not in k)
assert all(abs(j[k+'_arm_gripper'])<.02 for k in ('left','right'))
assert r.system.get_static_info(timeout=2).device_sn=='CONFIGURE_DEVICE_IDENTITY'
guard()""")
src=src.replace('home_envelope.json','home_check_041302.json').replace("src('native_home85.py')",repr(stage)).replace('r.robot_control.homing(','r.left_arm.reset(')
src=src.replace("take='tower85-'+prefix[6:-1]","take='tower85-leftreset-041302'")
assert 'r.robot_control.homing(' not in src and 'set_joint_positions' not in src
(p/'left_only_041302.py').write_text(src)
