from approach85 import *
j=current(5);p,b=tcp(j)
for angle in [-3,-5,-7,-9,-12]:
 for off,drop in [(.016,.015),(.025,.025),(.035,.045),(.04,.072)]:
  goal=p+[off,0,-drop];rot=R.from_euler('y',angle,degrees=True).as_matrix()@b
  def err(a):
   v,r=tcp(a);return np.r_[v-goal,.16*R.from_matrix(r@rot.T).as_rotvec()]
  a=least_squares(err,j,bounds=(lo+.001,hi-.001)).x
  if np.all(a<np.array([.3,2.2,0,1.1,.05,.25])) and np.all(a>[-.02,0,-2.1,-.02,-.15,-.02]):print(angle,off,drop,a.round(6),max(abs(j-a)))
