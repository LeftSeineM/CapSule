from pathlib import Path
from scipy.spatial import ConvexHull
exec(Path('side85_poses.py').read_text().split('out=[]')[0].replace('current(4)','current(5)'))
exec('def gap(x):'+Path('side85_sweep.py').read_text().split('def gap(x):')[1].split('poses=json')[0])
out=[]
for dx,dz in [(0,-.008),(.004,-.01),(.004,-.016),(.008,-.02),(.01,-.025),(.014,-.03)]:
 for angle in range(0,-17,-1):
  rot=R.from_euler('y',angle,degrees=True).as_matrix()@b
  def err(a):
   v,r=tcp(a);return np.r_[v-p-[dx,0,dz],.16*R.from_matrix(r@rot.T).as_rotvec()]
  a=least_squares(err,j,bounds=(lo+.001,hi-.001)).x
  if np.all(a<np.array([.3,2.199,0,1.1,.05,.25])) and np.all(a>[-.02,0,-2.1,-.02,-.15,-.02]) and np.linalg.norm(err(a))<.0002:
   print(dx,dz,angle,a.round(6),max(abs(a-j)).round(3),gap(a),[round(bounds(k)[0,2],4) for k in tips]);out.append(dict(dx=dx,dz=dz,angle=angle,q=a.tolist(),gap=gap(a)));break
Path('side85_down.json').write_text(json.dumps(out))

