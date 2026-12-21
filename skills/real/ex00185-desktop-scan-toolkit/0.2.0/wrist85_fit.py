from wrist85 import *
# Hand-picked visible corners, coordinates in 300x200 crops
obs=np.array([[[123,158],[147,153],[0,0],[0,0]],[[125,146],[150,140],[0,0],[0,0]],[[126,132],[153,126],[162,168],[135,174]],[[124,119],[154,112],[167,163],[136,170]],[[123,104],[158,96],[172,155],[137,164]],[[119,86],[161,76],[178,147],[136,158]]],float)
valid=obs[:,:,0]>0;obs+=[125,100]
cams=[cam(i) for i in range(8,14)]
g=tcp([q[k] for k in names])[0]
local=np.array([[.032,.0185],[.032,-.0185],[-.032,-.0185],[-.032,.0185]])
def pred(x):
 X,Y,ang,f,cx,cy,dx,dy=x
 pts=np.c_[local@R.from_euler('z',ang).as_matrix()[:2,:2].T+[X,Y],np.full(4,.788)]
 a=[]
 for T in cams:
  tt=T.copy();tt[:3,3]+=T[:3,:3]@np.array([dx,dy,0])
  a.append(xy(tt,pts)*f+[cx,cy])
 return np.array(a)
results=[]
for shift in [0,-.015,.015]:
 for center in [290,320,350]:
  def fn(x):
   return (pred([*x,center,240,shift,0])-obs)[valid].ravel()
  sol=least_squares(fn,[.72,.35,.3,270],bounds=([.63,.25,-.2,120],[.82,.45,.8,450]))
  X,Y,ang,f=sol.x;err=np.sqrt(np.mean(sol.fun**2));diff=(sol.x[:2]-g[:2])*1000
  results.append(dict(assumed_dx_mm=shift*1000,assumed_cx=center,fx_fit=f,rms_px=err,tip_offset_mm=diff.tolist()))
  print(shift,center,round(f,1),round(err,2),diff.round(1))
Path('wrist85_fit.json').write_text(json.dumps(results,indent=2))
def fitproj(x,center,dy):
 X,Y,ang,f,rx,ry=x
 pts=np.c_[local@R.from_euler('z',ang).as_matrix()[:2,:2].T+[X,Y],np.full(4,.788)]
 a=[]
 for T in cams:
  tt=T.copy();tt[:3,3]+=T[:3,:3]@np.array([0,dy,0]);tt[:3,:3]=T[:3,:3]@R.from_rotvec([rx,ry,0]).as_matrix()
  a.append(xy(tt,pts)*f+[center,240])
 return np.array(a)
fit=[]
for cx in [290,320,350]:
 for dy in [-.015,0,.015]:
  def fn(x):return (fitproj(x,cx,dy)-obs)[valid].ravel()
  s=least_squares(fn,[.72,.35,.3,270,0,0],bounds=([.6,.24,-.2,120,-.5,-.5],[.84,.46,.8,450,.5,.5]))
  diff=(s.x[:2]-g[:2])*1000
  print(cx,dy,round(np.mean(s.fun**2)**.5,2),diff.round(2),s.x[2:].round(3))
  fit.append([cx,dy,np.mean(s.fun**2)**.5,diff.tolist(),s.x.tolist()])
Path('wrist85_sensitivity.json').write_text(json.dumps(fit,indent=2))
