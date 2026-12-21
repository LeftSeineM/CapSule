from approach85 import *
import approach85 as mod
mod.run='run85-20261219-043900-'
j=current(3);p,b=tcp(j)
print('tips',np.array([bounds(k) for k in tips]))
print('actual',p,b)
results=[]
for angle in [0,-1,-2,-3,-4,-5,-6,-8,-10]:
 for off,drop in [(.006,0),(.012,0),(.016,0),(.02,0),(.03,0),(.015,.01),(.02,.02),(.03,.03),(.04,.04)]:
  goal=p+[off,0,-drop];rot=R.from_euler('y',angle,degrees=True).as_matrix()@b
  def err(a):
   v,r=tcp(a);return np.r_[v-goal,.16*R.from_matrix(r@rot.T).as_rotvec()]
  a=least_squares(err,j,bounds=(lo+.001,hi-.001)).x
  valid=bool(np.all(a<np.array([.3,2.2,0,1.1,.05,.25])) and np.all(a>[-.02,0,-2.1,-.02,-.15,-.02]) and max(abs(a-j))<.24 and max(abs(err(a)))<.0001)
  results.append(dict(angle=angle,dx=off,dz=-drop,q=a.tolist(),valid=valid))
  if valid:print(angle,off,drop,a.round(6),max(abs(j-a)))
Path('near85_grid.json').write_text(json.dumps(results,indent=2))
