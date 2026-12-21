from openpath85 import *
run='run85-20261219-042811-'
def current(i):
 j=json.load(open(run+str(i)+'.json'))['state']['joints'];q.update(j);grip(j['left_arm_gripper'])
 return np.array([j[k] for k in names])
s=current(2);v,r=tcp(s)
tips=['left_arm_gripper_'+k+'_link' for k in ('left','right')]
def solve(z,offset=0):
 goal=v+[offset,0,z]
 def err(x):
  p,b=tcp(x);return np.r_[p-goal,.16*R.from_matrix(b@r.T).as_rotvec()]
 return least_squares(err,s,bounds=(lo+.001,hi-.001)).x
if __name__=='__main__':
 print(v,r)
 clouds=[trimesh.load('obj%02d.ply'%i).vertices for i in (2,6)]
 delta=np.array(json.load(open('quality.json'))['shift_mm'])/1000
 for z in [0,-.02,-.04,-.06,-.08,-.1,-.12,-.13]:
  a=solve(z);p,b=tcp(a)
  pair=[bounds(k) for k in tips]
  print(z,a.round(4),p.round(4),min(x[0,2] for x in pair).round(4))
  if z in [0,-.12]:
   print('edges',np.round(pair,4))
   for c in clouds:
    print('object xy',c.min(0).round(3),c.max(0).round(3))
    for shift in (0,delta):print('mm',[[round(1000*np.linalg.norm(np.maximum(0,np.maximum(box[0]-c-shift,c+shift-box[1])),axis=1).min(),2)] for box in pair])
