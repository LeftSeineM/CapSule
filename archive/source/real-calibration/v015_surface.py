"""No transport or actuation. Render gripper mesh into the native depth camera.
Score the same visible interior rays for every contender. Do not estimate an ICP
transform on validation data. Observed surfaces are a proxy, not tool-tip truth.
"""
from datasets import *
from v012_planes import geometry,arm_models,mesh_min,design,stats
from table65 import optics
from v002_plan import burst
from functools import lru_cache
from numba import njit
S=W/'.tmp/height65_dec19'
cv2.setNumThreads(1)
@njit(cache=True)
def raster(uv,z,labels):
 depth=np.full((400,640),np.inf);code=np.zeros((400,640),np.int32)
 for k in range(len(z)):
  if z[k].min()<=40:continue
  a,b,c=uv[k]
  v0,v1=b-a,c-a
  det=v0[0]*v1[1]-v1[0]*v0[1]
  if abs(det)<1e-7:continue
  xmin=max(0,int(np.ceil(min(a[0],b[0],c[0]))));xmax=min(639,int(max(a[0],b[0],c[0])))
  ymin=max(0,int(np.ceil(min(a[1],b[1],c[1]))));ymax=min(399,int(max(a[1],b[1],c[1])))
  for y in range(ymin,ymax+1):
   for x in range(xmin,xmax+1):
    u=(v1[1]*(x-a[0])-v1[0]*(y-a[1]))/det
    v=(-v0[1]*(x-a[0])+v0[0]*(y-a[1]))/det
    if u>=0 and v>=0 and u+v<=1:
     d=1/((1-u-v)/z[k,0]+u/z[k,1]+v/z[k,2])
     if d<depth[y,x]:depth[y,x]=d;code[y,x]=labels[k]
 return depth,code

@lru_cache(None)
def model():
 arms=arm_models()
 return arms
@lru_cache(None)
def tris(linkname):
 link=next(v for v in geometry.model.findall('link') if v.get('name')==linkname)
 elem=link.find('collision/geometry/mesh')
 name=elem.get('filename').split('/')[-1] if elem is not None else 'arm_link6.STL'
 return np.frombuffer(geometry.geom.read(name),dtype=geometry.rawtype,offset=84)['v'].astype(float)
def project(side,q,grip,j):
 a=model()[side]
 _,transforms=a.fk(q,grip)
 verts=[];lbl=[]
 for link in a.mesh:
  f=transforms[link]; pts=tris(link)@f[:3,:3].T+f[:3,3]
  if 'gripper' in link:label=1 if 'base' in link else 2
  else:label=3
  verts.append(pts);lbl.extend([label]*len(pts))
 v=np.concatenate(verts)*1000
 v[:,:,2]+=(j['lift_joint']-.5)*1000
 o,R=optics(j);c=(v-o)@R;k=np.array(CAL['depth_K']).reshape(3,3)
 uv=c[:,:,:2]/c[:,:,2:] * [k[0,0],k[1,1]]+[k[0,2],k[1,2]]
 return raster(uv,c[:,:,2],np.array(lbl))
def prediction(side,q,grip):
 d=load(ROOT/'v012_planes.json')
 a=model()[side]
 def delta(x):
  pt=mesh_min(a,x,grip,d['old_plane'])
  return pt[2]-(design(pt[None])@d['old_plane'])[0]
 J=np.array([(delta(q+v)-delta(q-v))/.0002 for v in np.eye(6)[1:3]*.0001])
 return np.r_[8,5*(1-2*side),.01*J]@d['shrinkage']['J23']
def board_z():
 return float(np.median([load(ROOT/f'v014_board_{tag}.json')['summary']['pnp_minus_depth_mm']for tag in ('A','B')]))
def evaluate(p,f,side):
 s=p['state'];j=s['positions'];q=np.array(s['q']).reshape(2,6)[side]
 g=s['grips'][side]
 pred,k=project(side,q,g,j)
 d=decode_depth(f['depth']).astype(float)
 o,R=optics(j);K=np.array(CAL['depth_K']).reshape(3,3)
 crops={};zshift=prediction(side,q,g)
 for name,num in [('body',1),('fingers',2)]:
  mask=(k==num).astype('uint8')
  inside=cv2.erode(mask,np.ones((7,7),np.uint8)).astype(bool)
  y,x=np.where(inside&(d>0))
  if len(x)<30:
   crops[name]=dict(n=len(x),reason='insufficient depth');continue
  gain=(np.c_[(x-K[0,2])/K[0,0],(y-K[1,2])/K[1,1],np.ones(len(x))]@R.T)[:,2]
  err=(pred[y,x]-d[y,x])*gain
  crops[name]=dict(n=len(x),interior=int(inside.sum()),delta_p10_med_p90=np.percentile(err,[10,50,90]),mad=np.median(abs(err-np.median(err))),abs_median=np.median(abs(err)),pct_over60=np.mean(abs(err)>60))
 return dict(shift=zshift,board=board_z(),surface=crops)
if __name__=='__main__':
 for tag in ['v013_live/restore','v005_live/still','v011_live/air30','v010_live/air']:
  x,f=burst(S/tag)[-1]
  for side in [0,1]:
   a=evaluate(x,f,side)
   print(tag,side,round(a['shift'],1),[(k,v['n'],np.round(v.get('delta_p10_med_p90',[]),1))for k,v in a['surface'].items()])
