from pathlib import Path
import sys,json,io,os,xml.etree.ElementTree as ET
os.chdir(Path(__file__).parent);sys.path.insert(0,'../../.tmp/cap_cv')
import numpy as np,cv2 as cv,trimesh
from PIL import Image
from scipy.spatial.transform import Rotation as R
from scipy.spatial import cKDTree
np.random.seed(85)
pre='check-20261219-033013-'
d=json.load(open('calibration.json'));static=json.load(open('check-20261219-032502-static.json'));tree={**static,**d['tf']}
urdf=ET.parse('live85.urdf')
joints={j.find('child').get('link'):j for j in urdf.findall('joint')}
q=json.loads(next(l[6:] for l in open(pre+'sdk.txt') if l.startswith('AFTER ')))['joints']
def fk(k):
 if k=='base_link':return np.eye(4)
 j=joints[k];t=np.eye(4);origin=j.find('origin')
 if origin is not None:
  t[:3,3]=np.fromstring(origin.get('xyz','0 0 0'),sep=' ');t[:3,:3]=R.from_euler('xyz',np.fromstring(origin.get('rpy','0 0 0'),sep=' ')).as_matrix()
 if j.get('type')!='fixed':
  if j.get('name') not in q:
   v=tree[k];t[:3,:3]=R.from_quat(v[2]).as_matrix();t[:3,3]=v[1]
  else:
   axis=np.fromstring(j.find('axis').get('xyz'),sep=' ');val=q[j.get('name')]
   if j.get('type')=='prismatic':t[:3,3]+=t[:3,:3]@axis*val
   else:t[:3,:3]=t[:3,:3]@R.from_rotvec(val*axis).as_matrix()
 return fk(j.find('parent').get('link'))@t
z=np.asarray(Image.open(io.BytesIO(Path(pre+'depth.bin').read_bytes()[12:])),float)*.001
K=np.array(d['info']['depth']['k']).reshape(3,3);im=cv.imread(pre+'head.jpg')
report={}
for side in ['left','right']:
 pts=[]
 for key in ['base','left','right','camera_base']:
  link=side+'_arm_gripper_'+key+'_link';el=urdf.find('link[@name="'+link+'"]/visual/geometry/mesh')
  mesh=trimesh.load(Path(el.get('filename')).name);T=fk(link)
  pts.append(mesh.sample(150000)@T[:3,:3].T+T[:3,3])
 p=np.vstack(pts);print(side,p.min(0),p.max(0),fk(side+'_arm_gripper_camera_color_frame')[:3,3])
 for method,color in [('driver',(0,175,255)),('description',(255,240,0))]:
  C=np.array(d[method]['depth']);xyz=(p-C[:3,3])@C[:3,:3]
  uv=xyz@K.T;u,v=np.rint(uv[:,:2]/uv[:,2:]).astype(int).T;ok=(u>=0)&(u<640)&(v>=0)&(v<400)
  pred=np.full_like(z,2.);np.minimum.at(pred,(v[ok],u[ok]),xyz[ok,2])
  valid=(cv.erode((pred<2).astype('uint8'),np.ones((5,5),np.uint8))>0)&(z>0)
  diff=(z-pred)[valid]*1000
  vv,uu=np.where(valid);obs=np.stack([uu,vv,np.ones(len(vv))],1)@np.linalg.inv(K).T*z[valid,None]
  distance=cKDTree(xyz).query(obs)[0]*1000
  result=dict(n=len(diff),z_mm=np.percentile(diff,[10,50,90]).tolist(),abs_z_mm=np.percentile(abs(diff),[50,90]).tolist(),nearest_mm=np.percentile(distance,[50,90]).tolist())
  print(side,method,result);report[side+method]=result
  C=np.array(d[method]['color']);uv=cv.projectPoints((p-C[:3,3])@C[:3,:3],np.zeros(3),np.zeros(3),np.array(d['info']['color']['k']).reshape(3,3),np.array(d['info']['color']['d']))[0].reshape(-1,2)
  mask=np.zeros(im.shape[:2],np.uint8);u,v=uv.round().astype(int).T;ok=(u>=0)&(u<1280)&(v>=0)&(v<720);mask[v[ok],u[ok]]=1
  cv.drawContours(im,cv.findContours(cv.dilate(mask,np.ones((3,3),np.uint8)),cv.RETR_EXTERNAL,cv.CHAIN_APPROX_SIMPLE)[0],-1,color,2)
cv.imwrite('fit85.jpg',im);Path('fit85.json').write_text(json.dumps(report,indent=2))
tips={}
for side,uv in [('left',[260,390]),('right',[1030,395])]:
 tip=np.mean([fk(side+'_arm_gripper_'+f+'_tip_link')[:3,3] for f in ('left','right')],0)
 for name in ('driver','description'):
  C=np.array(d[name]['color']);pc=(tip-C[:3,3])@C[:3,:3]
  Kc=np.array(d['info']['color']['k']).reshape(3,3);dc=np.array(d['info']['color']['d'])
  pred=cv.projectPoints(pc[None,:],np.zeros(3),np.zeros(3),Kc,dc)[0].reshape(2)
  dist=np.linalg.norm(pred-uv)
  tips[side+name]=dict(projected=pred.tolist(),approx_visible_end=uv,difference_px=dist,approx_transverse_mm=dist*pc[2]/Kc[0,0]*1000)
print(tips)
Path('tips85.json').write_text(json.dumps(tips,indent=2))
