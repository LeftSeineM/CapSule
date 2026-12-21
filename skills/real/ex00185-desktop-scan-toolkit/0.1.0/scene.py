import os,sys,io,json,hashlib,time
from pathlib import Path
os.chdir(Path(__file__).resolve().parent)
sys.path.insert(0,'../../.tmp/cap_cv')
import cv2 as cv,numpy as np
from scipy.spatial.transform import Rotation as R
from scipy.spatial import cKDTree
from PIL import Image
def save(n,x):Path(n+'.json').write_text(json.dumps(x,indent=2,default=lambda z:z.tolist(),allow_nan=False))
def load(n):return json.loads(Path(n).read_bytes())
pre='check-20261219-'
a,b,c=[pre+t+'-' for t in ('032352','032255','032006')]
static=load(pre+'032502-static.json')
I=load(a+'intr.txt')
def K(k):return np.array(I[k]['k']).reshape(3,3)
D=np.array(I['color']['d'])
tf={};meta={}
for p in [a,b,c]:
 m=meta[p]={}
 for l in Path(p+'sdk.txt').read_text().splitlines():
  if l.startswith('TF '):tf.update(json.loads(l[3:]))
  if l.startswith(('AFTER','BEFORE')):m[l.split()[0]]=json.loads(l.split(' ',1)[1])
  if l.startswith('FRAME'):
   _,n,t,r,h,_=l.split();f=p+n+('.bin' if n=='depth' else '.jpg')
   assert hashlib.sha256(Path(f).read_bytes()).hexdigest()==h
   m[n]=dict(file=f,stamp_ns=int(t),received_ns=int(r),sha=h)
 m['skew_ms']=(max(m[n]['stamp_ns'] for n in ['head','depth','left','right'])-min(m[n]['stamp_ns'] for n in ['head','depth','left','right']))/1e6
save('frames',meta)
def matrix(row):
 T=np.eye(4);T[:3,:3]=R.from_quat(row[2]).as_matrix();T[:3,3]=row[1];return T
def pose(k,tree):
 T=np.eye(4)
 for _ in range(30):
  if k=='base_link':return T
  row=tree[k];T=matrix(row)@T;k=row[0]
 raise ValueError(k)
def chain(tree):return {n:pose(k,tree) for n,k in zip(['depth','color','left','right'],['camera_head_front_depth_optical_frame','camera_head_front_color_optical_frame','left_arm_gripper_camera_color_frame','right_arm_gripper_camera_color_frame'])}
A=chain({**static,**tf});B=chain({**tf,**static})
save('calibration',dict(driver=A,description=B,info=I,tf=tf,depth_unit_m_assumed=.001))
print(A['depth'],B['depth'],np.linalg.norm(A['depth'][:3,3]-B['depth'][:3,3]))
polys=[[[325,279],[356,274],[362,323],[333,330],[325,310]],[[308,377],[342,369],[354,427],[318,438],[308,417]],[[810,260],[838,261],[846,292],[839,312],[811,310]],[[924,335],[959,344],[958,379],[949,400],[916,392]],[[966,272],[1003,280],[997,332],[957,323]],[[220,343],[261,335],[273,341],[271,374],[230,382]],[[476,499],[846,477],[864,531],[861,541],[472,568]],[[548,586],[818,587],[830,665],[541,667]]]
hold=[[[329,411],[361,407],[367,457],[336,463],[329,441]],[[307,509],[342,501],[349,563],[313,571],[305,550]],[[807,392],[835,393],[841,423],[835,444],[807,442]],[[921,467],[955,473],[956,509],[949,532],[916,524]],[[958,404],[995,412],[992,464],[952,455]],[[223,474],[264,467],[275,473],[271,506],[229,514]],[[471,636],[850,612],[871,670],[868,679],[464,710]]]
def label(ps):
 l=np.zeros((720,1280),np.uint8)
 for i,poly in enumerate(ps,1):cv.fillPoly(l,[np.array(poly,np.int32)],i)
 return l
labels=label(polys)
cv.imwrite('labels.png',labels);cv.imwrite('hold.png',label(hold))
roi=label([[[220,281],[1050,273],[1110,375],[1020,380],[995,478],[1000,555],[1080,680],[290,680],[285,450],[272,386],[165,389]]])
roi[labels>0]=1
def depth(p):return np.array(Image.open(io.BytesIO(Path(p+'depth.bin').read_bytes()[12:])))
z=np.array([depth(p) for p in (a,b,c)])
keep=(z.min(0)>0)&(np.ptp(z,axis=0)<=10)
v,u=np.where(keep);Z=np.median(z[:,v,u],axis=0)*.001
P=(np.stack([u,v,np.ones(len(u))],1)@np.linalg.inv(K('depth')).T)*Z[:,None]
T=np.linalg.inv(A['color'])@A['depth']
uv=cv.projectPoints(P,cv.Rodrigues(T[:3,:3])[0],T[:3,3],K('color'),D)[0].reshape(-1,2).round().astype(int)
x,y=uv.T;ok=(x>=0)&(x<1280)&(y>=0)&(y<720)
ok[ok]=roi[y[ok],x[ok]]>0
x,y=x[ok],y[ok];P=P[ok]
Q=P@A['depth'][:3,:3].T+A['depth'][:3,3]
L=labels[y,x]
bg=cv.dilate(labels,np.ones((17,17),np.uint8))[y,x]==0
M=np.c_[Q[:,:2],np.ones(len(Q))]
good=bg.copy()
for tol in [.03,.012,.008,.006]:
 coef=np.linalg.lstsq(M[good],Q[good,2],rcond=None)[0];H=(Q[:,2]-M@coef)*1000;good=bg&(abs(H)<tol*1000)
print('table',coef,good.sum(),np.percentile(abs(H[bg]),[50,95]),np.percentile(Q[good],(0,100),axis=0))
for i in range(1,9):
 j=L==i;print(i,j.sum(),np.round(np.percentile(H[j],[5,50,90,99]),1),np.round(np.median(Q[j],0),3))
def ply(f,xyz,col):
 with open(f+'.ply','wb') as stream:
  stream.write(('ply\nformat binary_little_endian 1.0\nelement vertex %d\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nend_header\n'%len(xyz)).encode())
  ar=np.empty(len(xyz),dtype=[('p','<f4',3),('c','u1',3)]);ar['p']=xyz;ar['c']=col[:,::-1];stream.write(ar.tobytes())
im=cv.imread(a+'head.jpg');col=im[y,x]
use=((L==0)&(abs(H)<8))|((L>0)&(H>3)&(H<60))
use[use]=cKDTree(Q[use]).query(Q[use],k=5)[0][:,-1]<.012
ply('scene',Q[use],col[use])
def box(q):
 xy=q[:,:2]*1000;cen=np.median(xy,axis=0);vals,V=np.linalg.eigh(np.cov(xy.T));V=V[:,::-1];lo,hi=np.percentile((xy-cen)@V,[1,99],axis=0)
 return cen+V@((lo+hi)/2),hi-lo,np.degrees(np.arctan2(*V[::-1,0]))%180
out={};ann=im.copy()
raster=np.zeros((650,1250,3),np.uint8);height=np.full(raster.shape[:2],np.nan,np.float32)
row,cl=np.rint([1000-Q[:,0]*1000,625-Q[:,1]*1000]).astype(int)
sel=use&(row>=0)&(row<650)&(cl>=0)&(cl<1250)
raster[row[sel],cl[sel]]=col[sel];height[row[sel],cl[sel]]=H[sel]
np.save('height_mm.npy',height)
def ink(img,pt,txt):
 cv.circle(img,pt,15,(45,50,25),-1,cv.LINE_AA);cv.putText(img,txt,(pt[0]-6,pt[1]+6),0,.56,(255,255,255),2,cv.LINE_AA)
for i in range(9):
 j=use&(L==i);p=Q[j];name='obj%02d'%i;ply(name,p,col[j]);cv.imwrite(name+'.png',((labels==i)&(roi>0)).astype('uint8')*255)
 xy,wh,angle=box(p);h=np.percentile(H[j],90) if i else 0
 out[name]=dict(kind=['table','wood','wood','wood','wood','thin wood','green unknown','long board','short board'][i],points=len(p),visible_center_mm=np.r_[xy,np.r_[xy,1000]@coef+h/2],visible_span_mm=np.r_[wh,h],axis_deg_mod180=angle if i else None,support='obj00 assumed' if i else None,views=[a,b,c],missing='bottom, occluded sides, cropped boundaries',confidence='unverified absolute pose',mask=name+'.png',cloud=name+'.ply')
 if i:
  poly=np.array(polys[i-1]);cv.polylines(ann,[poly],True,(0,215,255),2);ink(ann,tuple(poly[0]-[0,19]),str(i))
  print(i,xy.round(1),wh.round(1),round(h,1),round(angle,1))
save('objects',out);cv.imwrite('objects.jpg',ann)
top=cv.dilate(raster,cv.getStructuringElement(cv.MORPH_ELLIPSE,(3,3)))
hm=cv.applyColorMap(np.clip((np.nan_to_num(height)+5)*5,0,255).astype('uint8'),cv.COLORMAP_VIRIDIS);hm[np.isnan(height)]=0
cv.imwrite('height.png',cv.dilate(hm,np.ones((3,3),np.uint8)))
for i,o in enumerate(out.values()):
 if i:
  X,Y,_=o['visible_center_mm'];ink(top,(round(625-Y),round(1000-X)),str(i))
cv.imwrite('top.png',top)
save('quality',dict(nonzero=np.mean(z>0,axis=(1,2)),points=int(use.sum()),stable_depth_fraction=keep.mean(),table_z_xy1_m=coef,background_abs_residual_mm_p50_p95=np.percentile(abs(H[bg]),[50,95]),grid_1mm_observed_cells=int(np.isfinite(height).sum()),shift_mm=(B['depth']-A['depth'])[:3,3]*1000,range_m=np.percentile(Q[use],[0,100],axis=0)))
from scipy.ndimage import distance_transform_edt
dist,ix=distance_transform_edt(np.isnan(height),return_indices=True)
for fn,img in [('ortho',raster),('height_view',hm)]:
 view=img[tuple(ix)];view[dist>5]=[25,23,20]
 for i,o in enumerate(out.values()):
  if i:
   X,Y,_=o['visible_center_mm'];ink(view,(round(625-Y),round(1000-X)-32),str(i))
 cv.imwrite(fn+'.png',view)
