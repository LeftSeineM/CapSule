from pathlib import Path
exec(Path('nearcheck85.py').read_text().split('a=np.array([.238902')[0].replace('current(3)','current(4)'))
from scipy.spatial import ConvexHull
def gap(x):
 tcp(x)
 out=[]
 for k in tips:
  T=fk(k);hull=ConvexHull(mesh[k]);eq=hull.equations
  out.append([])
  for cloud in pts:
   for d in (0,sh):
    w=(cloud+d-T[:3,3])@T[:3,:3]
    dist=(w@eq[:,:3].T+eq[:,3]).max(axis=1)
    out[-1].append(round(float(dist.min())*1000,1))
 return out
poses=json.load(open('side85_poses.json'))
for o in poses:
 print(o['dx'],o['dz'],gap(o['q']))
a=np.array(poses[2]['q'])
rows=np.linspace(j,a,12);res=validate(rows);res['gaps']=[gap(x) for x in rows]
print('sweep',np.min(res['gaps'],axis=0))
Path('side85_sweep.json').write_text(json.dumps(res))
