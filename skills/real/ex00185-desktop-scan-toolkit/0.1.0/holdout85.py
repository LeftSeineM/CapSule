from wrist85 import *
trials=json.load(open('fit_joint85.json'));results=[]
for z in trials:
 X,Y,ang,f,rx,ry,dx,dy=z['params'];C=cam(13);tt=C.copy();tt[:3,3]+=C[:3,:3]@np.array([dx,dy,z['dz']]);tt[:3,:3]=C[:3,:3]@R.from_rotvec([rx,ry,0]).as_matrix()
 def plane(uv):
  v=tt[:3,:3]@np.r_[(np.array(uv)-[z['cx'],z['cy']])/f,1]
  return tt[:3,3]+v*((.788-tt[2,3])/v[2])
 rear=plane([259,55]);front=plane([273,217])
 for key in ['driver','description']:
  H=np.array(ds[key]['color']);rays=cv.undistortPoints(np.array([[341.,292.],[326.,393.]]).reshape(-1,1,2),K,D).reshape(-1,2);world=np.c_[rays,np.ones(2)]@H[:3,:3].T;pts=H[:3,3]+world*((.788-H[2,3])/world[:,2:])
  check=1000*((rear-front)-(pts[0]-pts[1]))
  results.append(dict(key=key,relative_error=check.tolist(),front_delta=((front-pts[1])*1000).tolist(),rear_delta=((rear-pts[0])*1000).tolist()))
Path('holdout85.json').write_text(json.dumps(results,indent=2))
for key in ['driver','description']:
 print(key,[(k,np.median([r[k] for r in results if r['key']==key],axis=0).round(1)) for k in ['relative_error','front_delta','rear_delta']])

