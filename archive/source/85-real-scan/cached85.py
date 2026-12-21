"""Offline only. Keep loaded meshes and per-link transforms for repeated checks."""
import time
start=time.perf_counter()
from current85 import *
import approach85 as ap
from functools import lru_cache
init_s=time.perf_counter()-start
def candidate(drop):
 ap.s=s.copy();ap.v,ap.r=tcp(s)
 a=ap.solve(-drop)
 assert np.all(a<np.array([.3,2.2,0,1.1,.05,.25])) and np.all(a>[-.02,0,-2.1,-.02,-.15,-.02])
 assert np.linalg.norm(tcp(a)[0]-ap.v-[0,0,-drop])<.0001
 return np.linspace(s,a,13)
def fast(rows):
 low={};high=0;pts=[];cache={}
 for row in rows:
  assert np.all(row>=lo) and np.all(row<=hi)
  pts.append(tcp(row)[0].tolist())
  transforms={k:fk(k) for k in objects}
  for k,o in objects.items():
   T=transforms[k];o.setTransform(fcl.Transform(T[:3,:3],T[:3,3]))
  for i,k in enumerate(left):
   T=transforms[k];P=mesh[k]@T[:3,:3].T+T[:3,3]
   high=max(high,float(P[:,2].max()))
   for name,val in [('side',P[:,1].min()),('above scene',P[:,2].min()-.8)]:
    low[name]=min(low.get(name,2),float(val))
   for l in body+left[:max(0,i-1)]:
    if (i==0 and l=='lift_link') or (i>=6 and l in left[5:]):continue
    pair=k+'/'+l
    rel=np.linalg.inv(T)@transforms[l]
    if pair in cache and np.max(np.abs(cache[pair][0]-rel))<1e-13:
     dist=cache[pair][1]
    else:
     dist=fcl.distance(objects[k],objects[l],fcl.DistanceRequest(),fcl.DistanceResult())
     cache[pair]=rel,dist
    low[pair]=min(low.get(pair,2),dist)
 return dict(distance=low,highest=high,tips=pts)
if __name__=='__main__':
 t=time.perf_counter();rows=candidate(.012);r=validate(rows);base=time.perf_counter()-t
 elapsed=[]
 for _ in range(3):
  t=time.perf_counter();rows=candidate(.012);z=fast(rows);elapsed.append(time.perf_counter()-t)
  assert set(r['distance'])==set(z['distance'])
  err=max(abs(r['distance'][k]-z['distance'][k]) for k in r['distance'])
  assert err<1e-9 and np.allclose(r['tips'],z['tips']) and abs(r['highest']-z['highest'])<1e-9
 report=dict(load_s=init_s,baseline_s=base,repeat_s=elapsed,max_gap_difference_m=err,not_executable=True,goal=rows[-1].tolist(),source=run,result=z)
 print({k:v for k,v in report.items() if k!='result'},z['distance']['above scene'])
 Path('cached85.json').write_text(json.dumps(report,indent=2))
