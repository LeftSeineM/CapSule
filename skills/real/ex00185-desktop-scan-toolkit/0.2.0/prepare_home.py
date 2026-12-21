from pathlib import Path
p=Path(__file__).parent
s=(p/'record_check.py').read_text()
s=s.replace("cmd=base+",'''expected=json.loads(src('home_envelope.json'))['initial']
code=code.replace(' # STAGE',textwrap.indent('expected='+repr(expected)+'\\n'+src('native_home85.py'),' '))
assert code.count('r.robot_control.homing(')==1
cmd=base+''')
s=s.replace("b,rc=run(cmd);","(out/(take+'.request')).open('x').close();b,rc=run(cmd);")
(p/'home_once85.py').write_text(s)
