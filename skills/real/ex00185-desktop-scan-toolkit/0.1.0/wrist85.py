from hover85 import *
from scipy.optimize import least_squares
run='run85-20261219-034502-'
ds=json.load(open('calibration.json'))
cf=np.array(json.load(open('quality.json'))['table_z_xy1_m'])
K=np.array(ds['info']['color']['k']).reshape(3,3);D=np.array(ds['info']['color']['d'])
corners=np.array([[308,377],[342,369],[344,410],[308,417]],float)
def project(cam,pixels,h):
 ray=cv.undistortPoints(pixels.reshape(-1,1,2),K,D).reshape(-1,2)
 t=cam[:3,3];vec=np.c_[ray,np.ones(len(ray))]@cam[:3,:3].T
 n=np.r_[-cf[:2],1.]
 return t+vec*((h-n@t)/(vec@n))[:,None]
def cam(i):
 j=json.load(open(run+str(i)+'.json'))['state']['joints'];q.update(j)
 return fk('left_arm_gripper_camera_color_frame')
def xy(T,p):
 v=(p-T[:3,3])@T[:3,:3];return v[:,:2]/v[:,2:]
models={}
for key in ['driver','description']:
 C=np.array(ds[key]['color']);offset=(np.array(ds[key]['depth'])-np.array(ds['driver']['depth']))[:3,3]
 h=cf[2]+.033+offset[2]-cf[:2]@offset[:2]
 pts=project(C,corners,h);uv=xy(cam(13),pts);g=tcp([q[k] for k in names])[0]
 print(key,pts.round(4),np.round(uv,3), 'center minus tip mm',(pts.mean(0)-g)*1000)
 print('side mm',np.linalg.norm(np.roll(pts,1,axis=0)-pts,axis=1)*1000)
 models[key]=dict(world=pts.tolist(),normalized=uv.tolist(),offset=((pts.mean(0)-g)*1000).tolist())
Path('wrist85_geometry.json').write_text(json.dumps(models,indent=2))
im=np.vstack([np.hstack([cv.imread(run+str(k)+'left.jpg')[100:300,125:425] for k in ks]) for ks in [[8,9,10],[11,12,13]]]);cv.imwrite('wrist85_series.jpg',im)
