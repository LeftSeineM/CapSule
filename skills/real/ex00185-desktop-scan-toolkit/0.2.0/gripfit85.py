from wrist85_fit import *
test=[]
for cx in (290,320,350):
 for cy in (220,240,260):
  for dz in [-.01,0,.01]:
   def residual(params,returnpts=False):
    X,Y,ang,f,rx,ry,dx,dy=params
    pts=np.c_[local@R.from_euler('z',ang).as_matrix()[:2,:2].T+[X,Y],np.full(4,.788)]
    projs=[]
    for T in cams:
     tt=T.copy();tt[:3,3]+=T[:3,:3]@np.array([dx,dy,dz]);tt[:3,:3]=T[:3,:3]@R.from_rotvec([rx,ry,0]).as_matrix()
     projs.append(xy(tt,pts)*f+[cx,cy])
    tip=xy(tt,g[None,:])[0]*f+[cx,cy]
    return np.r_[(np.array(projs)-obs)[valid].ravel(),tip-[314,266]]
   s=least_squares(residual,[.72,.35,.28,270,-.15,.07,0,-.012],bounds=([.62,.24,-.2,120,-.5,-.5,-.035,-.035],[.84,.46,.8,450,.5,.5,.035,.035]))
   test.append(dict(cx=cx,cy=cy,dz=dz,rms_px=float(np.mean(s.fun**2)**.5),tip_error=np.linalg.norm(s.fun[-2:]),offset_mm=((s.x[:2]-g[:2])*1000).tolist(),params=s.x.tolist()))
Path('fit_joint85.json').write_text(json.dumps(test,indent=2))
print('rms min max',min(r['rms_px'] for r in test),max(r['rms_px'] for r in test))
print('offset ranges',np.percentile([r['offset_mm'] for r in test],[0,100],axis=0))
print('best',min(test,key=lambda r:r['rms_px']))
