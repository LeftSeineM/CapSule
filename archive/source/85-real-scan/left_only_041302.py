from pathlib import Path
import json,textwrap
exec(Path(__file__).with_name('check85.py').read_text().split("try:\n save")[0])
def src(n):return (out/n).read_text(encoding='utf-8-sig')
take='tower85-leftreset-041302'
print(take)
base=src('sdk.read.sh').split(" print('BEFORE'")[0]
mon=src('ros.read.sh').split('\n',1)[1].rsplit('\nPY',1)[0].replace('CAPTURE_SECONDS = 4','CAPTURE_SECONDS = 40')
code=src('health85.py')+'\ntake='+repr(take)+'\nmonitor='+repr(mon)+'\n'+src('record85.py')
expected=json.loads(src('home_check_041302.json'))['initial']
code=code.replace(' # STAGE',textwrap.indent('expected='+repr(expected)+'\n'+"from x2robot.sdk import RobotModeParam,RobotWorkMode\ndef startcheck():\n guard();bus()\n assert r.system.get_static_info(timeout=2).device_sn=='CONFIGURE_DEVICE_SERIAL'\n read=obs();j=read['joints']\n assert all(abs(j[k]-v)<.005 for k,v in expected.items())\n assert abs(read['lift_m']-.5)<.002 and all(abs(j[k+'_arm_gripper'])<.02 for k in ('left','right'))\n assert min(counts.values())>10\n guard()\nstartcheck()\nlog('mode_request')\nreply=r.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.SDK),timeout=5)\nlog('mode_reply',reply=str(reply))\nif not reply.is_success:raise RuntimeError('mode refused')\ntime.sleep(.35)\nguard();bus()\nj=obs()['joints']\nassert all(abs(j[k]-v)<.005 for k,v in expected.items() if 'gripper' not in k)\nassert all(abs(j[k+'_arm_gripper'])<.02 for k in ('left','right'))\nassert r.system.get_static_info(timeout=2).device_sn=='CONFIGURE_DEVICE_SERIAL'\nguard()\nlog('left_reset_request')\ntry:\n reply=r.left_arm.reset(timeout=20)\n log('left_reset_reply',reply=str(reply))\n if not reply.is_success:raise RuntimeError('home refused')\n stable=0\n for _ in range(60):\n  guard();m=obs();log('feedback',readback=m)\n  stable=stable+1 if max(abs(v) for k,v in m['joints'].items() if '_arm_joint' in k)<.06 else 0\n  if stable>=3:break\n  time.sleep(.12)\n if stable<3:raise RuntimeError('home unsettled')\nfinally:\n log('post_home_read',readback=obs(),fault=str(h.fault))\n",' '))
assert code.count('r.left_arm.reset(')==1
cmd=base+textwrap.indent(code,' ')+'\nfinally:\n r.close()\nPY\n'
try:
 h,rc=run(check);assert h.startswith(b'xr-ex001-85\n98d64e75-7032-4d96-82bf-4a09784d3a72') and b'ec:1a:c3:3e:f7:6c' in h and b'ESTAB' not in h and b':8770' not in h
 (out/(take+'.request')).open('x').close();b,rc=run(cmd);(out/(take+'.txt')).write_bytes(b);print(rc,b.decode()[-1450:])
 print(run(src('post.read.sh'))[0].decode())
 with paramiko.SFTPClient.from_transport(t) as ftp:
  folder='CONFIGURE_LOCAL_PATH'+take
  for f in ftp.listdir(folder):
   if f.endswith(('.jpg','.jsonl','.log','.mjpg')):ftp.get(folder+'/'+f,str(out/(take+'-'+f)))
finally:t.close()
