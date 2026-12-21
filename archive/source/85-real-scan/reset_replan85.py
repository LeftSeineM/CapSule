from clearance85 import *
import ast,hashlib
pre='check-20261219-040207-'
j=json.loads(next(l[6:] for l in open(pre+'sdk.txt') if l.startswith('AFTER ')))['joints'];q.update(j)
s=np.array([j[k] for k in names]);print('tip',tcp(s)[0])
old=np.array(json.load(open('reverse85.json'))['nodes']);nodes=np.vstack([s,old[5:]])
start=time.perf_counter()
rows=np.vstack([np.linspace(a,b,12) for a,b in zip(nodes,nodes[1:])])
res=validate(rows)
res.update(status='offline only; actual tracking stop remains',planning_s=time.perf_counter()-start,nodes=nodes.tolist(),samples=len(rows),max_step=float(abs(np.diff(nodes,axis=0)).max()))
Path('reset_replan85.json').write_text(json.dumps(res,indent=2))
print(res['planning_s'],res['max_step'])
import cv2
sources={};ns=dict(np=np,cv2=cv2)
for f,keys in [('../Isaac_EX001搭塔/tower_signals.py',('fingers',)),('../../.tmp/prove65-new0821/capture.py',('wood','cue'))]:
 data=Path(f).read_bytes();sources[f]=hashlib.sha256(data).hexdigest()
 for node in ast.parse(data).body:
  if isinstance(node,ast.FunctionDef) and node.name in keys:exec(compile(ast.Module(body=[node],type_ignores=[]),f,'exec'),ns)
report={}
for f in [pre+'left.jpg','run85-20261219-040005-0left.jpg','run85-20261219-034502-13left.jpg','../Isaac_EX001搭塔/65_首件底柱_1216_after_lift_left.jpg']:
 img=cv2.imdecode(np.frombuffer(Path(f).read_bytes(),np.uint8),1)
 report[f]=ns['cue'](img);print(f,report[f])
Path('wrist_reuse85.json').write_text(json.dumps(dict(sources=sources,results=report),indent=2,ensure_ascii=False))
