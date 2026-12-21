from openpath85 import *
prefix='check-20261219-045735-'
initial=json.loads(next(l[6:] for l in open(prefix+'sdk.txt') if l.startswith('AFTER ')))['joints']
q.update(initial);s=np.array([q[n] for n in names])
plane=np.array(json.load(open('quality.json'))['table_z_xy1_m'])
def heights(row,opening):
 tcp(row);grip(opening);z=[]
 for k in ['left_arm_gripper_left_link','left_arm_gripper_right_link']:
  T=fk(k);P=mesh[k]@T[:3,:3].T+T[:3,3]
  z.append(float((P[:,2]-np.c_[P[:,:2],np.ones(len(P))]@plane).min()))
 return z
if __name__=='__main__':
 path=np.linspace(s,q0,81)
 for op in [.77916,.40,.005]:
  zz=np.array([heights(v,op) for v in path]);print(op,zz.min(),zz[:7].min(axis=1),zz[-1])
 grip(initial['left_arm_gripper'])
 m=validate(path)
 print('tip z',np.array(m['tips'])[:8,2])
 Path('reset045735.json').write_text(json.dumps(dict(initial=initial,nominal=q0.tolist(),geometry=m)))
