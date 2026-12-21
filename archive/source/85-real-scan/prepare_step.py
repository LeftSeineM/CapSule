from pathlib import Path
p=Path(__file__).parent
s=(p/'home_once85.py').read_text()
s=s[:s.index('expected=')]+'''import numpy as np
prev=sys.argv[1];factor=float(sys.argv[2])
expected=[json.loads(l)['readback']['joints'] for l in src(prev+'-events.jsonl').splitlines() if json.loads(l)['event']=='after'][-1]
names=['left_arm_joint'+str(i) for i in range(1,7)]
init=np.array([expected[k] for k in names])
home=[json.loads(l)['readback']['joints'] for l in src('tower85-20261219-033725-events.jsonl').splitlines() if json.loads(l)['event']=='after'][-1]
q0=np.array([home[k] for k in names])
target=q0+factor*(np.array([.187,2.135,-1.947,.953,-.078,.169])-q0)
assert 0<factor<=1 and np.max(abs(target-init))<=.25
u=np.linspace(0,1,1+max(40,int(np.max(abs(target-init))/.0025)))
rows=(init+(target-init)*(10*u**3-15*u**4+6*u**5)[:,None]).tolist()
assert all(0<q[1]<3.665 and -2.792<q[2]<0 for q in rows)
code=code.replace(' # STAGE',textwrap.indent('expected='+repr(expected)+'\\nnames='+repr(names)+'\\nrows='+repr(rows)+'\\n'+src('left_segment.py'),' '))
''' +s[s.index('cmd=base+'):]
(p/'step85.py').write_text(s)
