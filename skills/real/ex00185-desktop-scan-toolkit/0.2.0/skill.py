"""85 high-level approach. Offline replay and callback interface. Never reissue a historical command."""
import time,json,ast,math,hashlib
from pathlib import Path
import numpy as np
HERE=Path(__file__).resolve().parent
OLD=HERE.parent/'Isaac_EX001搭塔'
def load_method(file,kind,name,scope):
 astree=ast.parse(file.read_bytes())
 owner=next(c for c in astree.body if isinstance(c,ast.ClassDef) and any(getattr(f,'name','')==name for f in c.body)) if kind else astree
 n=next(n for n in owner.body if isinstance(n,ast.FunctionDef) and n.name==name)
 exec(compile(ast.Module(body=[n],type_ignores=[]),str(file),'exec'),scope)
 return scope[name]
def require(ok,msg):
 if not ok:raise ValueError(msg)
legacy=OLD/'sdk65_lean.py'
post=HERE.parents[1]/'.tmp/prove65-new0821/post.py'
def prepare(start,targets,right):
 # Retain the old trajectory interpolator without importing its hardware owner.
 scope=dict(np=np,math=math,ACTIVE={'left':range(6)},DEFAULT_PERIOD=.025,_number=lambda n:isinstance(n,(int,float)) and math.isfinite(n),_require=require)
 segment=load_method(legacy,True,'_execute_segment',scope)
 class Interpolator:
  def _execute_trajectory(self,cmd):return cmd
 path=np.array([start,*targets],dtype=float)
 require(path.shape==(len(targets)+1,6) and np.isfinite(path).all(),'bad shape')
 require(np.all(path>[-.02,0,-2.1,-.02,-.15,-.02]) and np.all(path<[.3,2.2,0,1.1,.05,.25]),'outside approach')
 require(abs(np.diff(path,axis=0)).max()<=.24,'unexpected node spacing')
 paired=np.stack([path,np.tile(right,(len(path),1))],1)
 plan=segment(Interpolator(),dict(side='left',path=paired,speed=.15,period_s=.025))
 dense=np.asarray(plan['samples'])
 require(np.all(dense[:,6:]==right) and np.max(abs(np.diff(dense[:,:6],axis=0)))<=.00375001,'step or arm mismatch')
 return dense[:,:6],plan['period_s']
def run_approach(start,targets,right,review,execute_checked):
 rows,period=prepare(start,targets,right)
 # Entire path is reviewed once. The caller owns live checks and the SDK session.
 require(review(rows,period) is True,'path rejected')
 return execute_checked(rows,period)
if __name__=='__main__':
 from openpath85 import *
 run='run85-20261219-042109-'
 events=[json.loads(l) for l in Path(run+'events.jsonl').read_text().splitlines()]
 begins=[x for x in events if x['event']=='begin'][:10]
 ends=[x for x in events if x['event']=='end'][:10]
 st=next(x['state']['joints'] for x in events if x['event']=='sample' and x['seq']==3)
 right=[st['right_arm_joint'+str(i)] for i in range(1,7)]
 q.update(st);grip(st['left_arm_gripper'])
 calls=[];evidence={}
 def review(rows,dt):
  # Geometry sampling at existing 85 resolution independently of controller samples.
  sampler=load_method(OLD/'tower_clearance.py',False,'samples',dict(np=np))
  path=np.array([begins[0]['start']]+[x['target'] for x in begins])
  nodes=np.array([x for x,_ in sampler(path,np.full((len(path),1),st['left_arm_gripper']))])
  nodes=np.vstack([nodes,rows[::10],rows[-1:]])
  m=validate(nodes);evidence.update(geometry_count=len(nodes),min_dist=m['distance'])
  return min(m['distance'].values())>0 and m['distance']['above scene']>.1
 def offline(rows,dt):
  calls.append(len(rows));evidence.update(nominal_duration_s=dt*(len(rows)-1),max_rate_rad_s=float(abs(np.diff(rows,axis=0)).max()/dt))
 start=begins[0]['start'];targets=[x['target'] for x in begins]
 t=time.perf_counter()
 run_approach(start,targets,right,review,offline)
 assert len(calls)==1
 try:run_approach(start,targets,right,lambda *_:False,offline)
 except ValueError:pass
 assert len(calls)==1
 elapsed=ends[-1]['wall']-begins[0]['wall'];active=sum(e['wall']-b['wall'] for b,e in zip(begins,ends))
 evidence.update(status='replay only; no SDK writes',old_s=elapsed,active_s=active,wait_s=elapsed-active,calls=calls,review_s=time.perf_counter()-t,source=run,old_interpolator_sha256=hashlib.sha256(legacy.read_bytes()).hexdigest())
 Path('whole85.json').write_text(json.dumps(evidence,indent=2))
 print({k:v for k,v in evidence.items() if k!='min_dist'})


def call(*args, **kwargs):
    """Enter through an explicitly configured local platform adapter."""
    raise RuntimeError("Configure the local device identity and approved platform adapter before calling this package")
