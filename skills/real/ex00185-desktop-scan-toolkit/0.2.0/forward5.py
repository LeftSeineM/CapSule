from close_review85 import *
q.update(j);grip(j['left_arm_gripper'])
s=np.array([q[k] for k in names]);p,b=tcp(s)
for a in range(0,-6,-1):
 rot=R.from_euler('y',a,degrees=True).as_matrix()@b
 def err(t):
  v,r=tcp(t);return np.r_[v-p-[.005,0,0],.16*R.from_matrix(r@rot.T).as_rotvec()]
 t=least_squares(err,s,bounds=(lo+.001,hi-.001)).x
 if not (np.all(t<np.array([.3,2.2,0,1.1,.05,.25])) and np.all(t>[-.02,0,-2.1,-.02,-.15,-.02]) and max(abs(t-s))<.24):continue
 print(a,t.round(6),max(abs(t-s)))
 if max(abs(t-s))>=.05:break
if not np.all(t<np.array([.3,2.2,0,1.1,.05,.25])):raise ValueError('limits')
path=np.linspace(s,t,13);rep=validate(path)
print('move',np.subtract(rep['tips'][-1],rep['tips'][0]))
print(assess(dict(j,**dict(zip(names,t))),cv.imread(source+'left.jpg')))
Path('forward5.json').write_text(json.dumps(dict(q=t.tolist(),start=j,sweep=rep)))
