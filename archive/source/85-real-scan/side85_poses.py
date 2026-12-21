from pathlib import Path
exec(Path('nearcheck85.py').read_text().split('a=np.array([.238902')[0].replace('current(3)','current(4)'))
exec('def check(x):'+Path('nearcheck85.py').read_text().split('def check(x):')[1].split("print('initial'")[0])
print('start',p,check(j))
out=[]
for dx,dz in [(.012,.006),(.016,.006),(.02,.006),(.02,0),(.015,-.005),(.02,-.012),(.025,-.02),(.03,-.03)]:
 for angle in range(0,-19,-1):
  rot=R.from_euler('y',angle,degrees=True).as_matrix()@b
  def err(a):
   v,r=tcp(a);return np.r_[v-p-[dx,0,dz],.16*R.from_matrix(r@rot.T).as_rotvec()]
  a=least_squares(err,j,bounds=(lo+.001,hi-.001)).x
  if np.all(a<np.array([.3,2.2,0,1.1,.05,.25])) and np.all(a>[-.02,0,-2.1,-.02,-.15,-.02]) and np.linalg.norm(err(a))<.0002:
   print(dx,dz,angle,a.round(6),max(abs(a-j)).round(3),check(a));out.append(dict(dx=dx,dz=dz,angle=angle,q=a.tolist(),gap=check(a)));break
Path('side85_poses.json').write_text(json.dumps(out))
