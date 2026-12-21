from openpath85 import *
pre='check-20261219-042653-'
j=json.loads(next(l[6:] for l in open(pre+'sdk.txt') if l.startswith('AFTER ')))['joints']
q.update(j);grip(j['left_arm_gripper'])
s=np.array([q[k] for k in names]);v,r=tcp(s)
goal=v+[0,.017,0]
def fun(x):
 t=x.copy();t[4]=s[4];p,b=tcp(t);return np.r_[p-goal,.05*R.from_matrix(b@r.T).as_rotvec(),x[4]-s[4]]
a=least_squares(fun,s,bounds=(lo+.001,hi-.001)).x;a[4]=s[4]
print(s,v,a,tcp(a)[0],fun(a))
rep=validate(np.linspace(s,a,12))
print('jaws',bounds('left_arm_gripper_left_link'),bounds('left_arm_gripper_right_link'))
Path('align2_candidate.json').write_text(json.dumps(dict(initial=j,target=a.tolist(),result=rep),indent=2))
