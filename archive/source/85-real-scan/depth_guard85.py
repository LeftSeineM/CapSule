from approach85 import *
from PIL import Image
import io
D=json.load(open('calibration.json'));I=D['info'];T=np.linalg.inv(D['driver']['color'])@D['driver']['depth']
def K(k):return np.array(I[k]['k']).reshape(3,3)
def examine(i):
 prefix=run+str(i)
 z=np.array(Image.open(io.BytesIO(Path(prefix+'depth.bin').read_bytes()[12:])))
 y,x=np.where(z>0)
 p=(np.stack([x,y,np.ones(len(x))],1)@np.linalg.inv(K('depth')).T)*z[y,x,None]*.001
 uv=cv.projectPoints(p,cv.Rodrigues(T[:3,:3])[0],T[:3,3],K('color'),np.array(I['color']['d']))[0].reshape(-1,2).round().astype(int)
 C=np.array(D['driver']['depth']);xyz=p@C[:3,:3].T+C[:3,3];im=cv.imread(prefix+'head.jpg');x,y=uv.T;ok=(x>=0)&(x<1280)&(y>=0)&(y<720)
 for n,l,t,r,b in [('cable',138,345,207,410),('outer',214,370,253,406),('inner',327,370,358,395),('wood',309,396,343,416),('green',237,348,272,377)]:
  a=ok&(x>=l)&(x<r)&(y>=t)&(y<b)
  if n in ['outer','cable']:a[a]=im[y[a],x[a]].max(1)<80
  if n=='green':a[a]=im[y[a],x[a],1].astype(float)>im[y[a],x[a],2]*1.3
  print(n,a.sum(),np.percentile(xyz[a,2],[5,25,50,75,95]).round(3) if a.any() else '-')
for i in [6,7]:examine(i)
