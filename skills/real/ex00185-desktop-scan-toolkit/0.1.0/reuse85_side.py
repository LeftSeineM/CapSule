from pathlib import Path
import ast,sys,hashlib,json
sys.path.insert(0,'../../.tmp/cap_cv')
import cv2,numpy as np
base=Path('../../.tmp/prove65-new0821')
old=Path('../Isaac_EX001搭塔')
print('prior tcp',json.load(open(old/'calibration.json'))['tcp'])
fn={'cv2':cv2,'np':np};sources={}
for file,methods in [(old/'tower_signals.py',['fingers']),(base/'capture.py',['cue','wood']),(base/'grasp_post.py',['qualified','holdpair'])]:
 sources[str(file)]=hashlib.sha256(file.read_bytes()).hexdigest()
 for n in ast.parse(file.read_bytes()).body:
  if isinstance(n,ast.FunctionDef) and n.name in methods:exec(compile(ast.Module(body=[n],type_ignores=[]),str(file),'exec'),fn)
report={}
for path in [base/'post-runs/l-probe02/s011_left.jpg',base/'post-runs/l-view03/s013_left.jpg',base/'pick65_firstbase_resume1_after_lift_left.jpg',Path('run85-20261219-043900-9left.jpg'),Path('run85-20261219-043900-10left.jpg')]:
 if not path.exists():continue
 im=cv2.imdecode(np.frombuffer(path.read_bytes(),np.uint8),1)
 cue=fn['cue'](im)
 mask=fn['wood'](im).astype('uint8');mask[:95]=0;mask[413:]=0
 _,_,stats,_=cv2.connectedComponentsWithStats(cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((7,7),'uint8')))
 biggest=sorted(stats[1:].tolist(),key=lambda x:-x[4])[0]
 report[str(path)]=dict(cue=cue,largest=biggest)
 if not cue['valid']:report[str(path)]['qualified']=fn['qualified'](dict(wood_between=False))
 print(path.name,cue,biggest)
Path('reuse85_side.json').write_text(json.dumps(dict(sources=sources,report=report),indent=2,default=float,ensure_ascii=False))
