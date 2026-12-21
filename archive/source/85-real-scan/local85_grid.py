from approach85 import *
import approach85 as mod
mod.s=current(5);mod.v,mod.r=tcp(mod.s)
rep=[]
for dz in [0,-.012,-.025,-.04,-.055,-.065]:
 for dx in [.01,.02,.03,.04]:
  a=solve(dz,dx);p,b=tcp(a)
  good=np.all(a<np.array([.3,2.2,0,1.1,.05,.25])) and np.all(a>[-.02,0,-2.1,-.02,-.15,-.02])
  print(round(dz,3),dx,good,a.round(4))
  rep.append(dict(dz=dz,dx=dx,target=a.tolist(),valid=bool(good)))
Path('local85_grid.json').write_text(json.dumps(rep))
