"""Offline 85 wrist adapter. No SDK connections or writes."""
import ast,sys,time,json,hashlib
from pathlib import Path
import numpy as np
here=Path(__file__).resolve().parent
sys.path.insert(0,str(here.parents[1]/'.tmp/cap_cv'))
import cv2
assets=here.parent/'Isaac_EX001搭塔'
old=here.parents[1]/'.tmp/prove65-new0821'
fn={'cv2':cv2,'np':np}
sources={}
for path,methods in [(assets/'tower_signals.py',['fingers']),(old/'capture.py',['cue','wood']),(old/'grasp_post.py',['qualified','holdpair']),(assets/'post_review.py',['gripped_patch_shift']),(here/'corner85.py',['top_face'])]:
 sources[str(path)]=hashlib.sha256(path.read_bytes()).hexdigest()
 for node in ast.parse(path.read_bytes()).body:
  if isinstance(node,ast.FunctionDef) and node.name in methods:exec(compile(ast.Module(body=[node],type_ignores=[]),str(path),'exec'),fn)
fn['fn']=fn
fn['wood']=fn['top_face']
def evaluate(im,grip,z):
 c=fn['cue'](im)
 if not c['valid']:return dict(valid=False,qualified=False)
 a=dict(c['hits'][0],grip=grip,jaw_z=z,valid=True)
 a['wood_between']=bool(abs(a['off'])<.26*a['span'] and 73<a['width']<145 and a['pixels']>11000 and 110<a['top']<209 and 274<a['bottom']<409)
 a['qualified']=fn['qualified'](a)
 return a
def pair(a,b):
 return bool(a['qualified'] and b['qualified'] and abs(a['off']-b['off'])<6 and abs(a['bottom']-b['bottom'])<10)
if __name__=='__main__':
 cv2.setNumThreads(1)
 r='run85-20261219-043900-'
 data=json.loads((here/(r+'review.json')).read_bytes())
 imgs=[cv2.imread(str(here/(r+str(i)+'left.jpg'))) for i in [9,10]]
 inputs=[(im,data['legacy_checks'][str(i)]['grip'],data['legacy_checks'][str(i)]['jaw_z']) for i,im in zip([9,10],imgs)]
 times=[]
 for k in range(36):
  t=time.perf_counter();a,b=[evaluate(*x) for x in inputs];times.append((time.perf_counter()-t)*1000)
 assert not pair(a,b) and a['valid'] and b['valid']
 assert not evaluate(np.zeros_like(imgs[0]),0,.0)['valid']
 stats=dict(source_sha256=sources,a=a,b=b,qualified_pair=pair(a,b),static_patch_shift_px=fn['gripped_patch_shift'](*imgs),two_frame_ms_p50_p95=np.percentile(times[6:],[50,95]).tolist(),note='same stationary open jaw pair, not a grasp or lift')
 print(stats['two_frame_ms_p50_p95'],stats['static_patch_shift_px'],stats['qualified_pair'])
 (here/(r+'adapter.json')).write_text(json.dumps(stats,indent=2,default=float))
