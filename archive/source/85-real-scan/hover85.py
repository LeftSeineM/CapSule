from envelope import *
from scipy.optimize import least_squares
p='tower85-20261219-033725-'
def final(p):
 return [json.loads(l)['readback']['joints'] for l in Path(p+'events.jsonl').read_text().splitlines() if json.loads(l)['event']=='after'][-1]
q.update(final(p))
names=['left_arm_joint'+str(i) for i in range(1,7)]
q0=np.array([q[n] for n in names])
def tcp(angles):
 q.update(zip(names,angles));t=fk('left_arm_gripper_base_link')
 return t[:3,3]+t[:3,:3]@np.array([.217,0,-.01]),t[:3,:3]
lo,hi=np.array([[float(joints['left_arm_link'+str(i)].find('limit').get(k)) for i in range(1,7)] for k in ['lower','upper']])
if __name__=='__main__':
 print('start',tcp(q0))
 for deg in [45,55,65,75,85,90]:
  rot=R.from_euler('y',deg,degrees=True).as_matrix()
  def err(x):
   v,r=tcp(x);return np.r_[v-[.715,.346,.91],.16*R.from_matrix(r@rot.T).as_rotvec()]
  res=least_squares(err,[.1,1.5,-1,1,0,0],bounds=(lo+.01,hi-.01))
  print(deg,res.x.round(3),err(res.x).round(4))
