from pathlib import Path
import json,textwrap
exec(Path(__file__).with_name('check85.py').read_text().split("try:\n save")[0])
def src(n):return (out/n).read_text(encoding='utf-8-sig')
take='tower85-'+prefix[6:-1]
print(take)
base=src('sdk.read.sh').split(" print('BEFORE'")[0]
mon=src('ros.read.sh').split('\n',1)[1].rsplit('\nPY',1)[0].replace('CAPTURE_SECONDS = 4','CAPTURE_SECONDS = 40')
code=src('health85.py')+'\ntake='+repr(take)+'\nmonitor='+repr(mon)+'\n'+src('record85.py')
expected=json.loads(src('home_envelope.json'))['initial']
code=code.replace(' # STAGE',textwrap.indent('expected='+repr(expected)+'\n'+src('native_home85.py'),' '))
assert code.count('r.robot_control.homing(')==1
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
