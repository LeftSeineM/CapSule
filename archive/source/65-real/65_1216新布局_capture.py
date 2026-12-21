from pairedview import *
from tower_signals import fingers
from tower_perception import depth_geometry

def wood(im):
 b,g,r=cv2.split(im.astype(float));return (r-b>16)&(r>75)&(g>b+3)
def cue(im):
 jaw=fingers(cv2.cvtColor(im,cv2.COLOR_BGR2GRAY));
 if jaw is None:return dict(valid=False,reason='no finger edges')
 a,b,y=map(int,jaw);c=(a+b)//2
 mask=wood(im).astype('uint8');mask[:95]=0;mask[413:]=0
 mask=cv2.morphologyEx(mask,cv2.MORPH_CLOSE,np.ones((7,7),'uint8'))
 n,labels,stats,_=cv2.connectedComponentsWithStats(mask)
 hits=[]
 for k,(x,v,w,h,num) in enumerate(stats):
  if k==0 or not 52<w<203 or not 88<h<275 or abs(x+w/2-c)>90 or num<6000:continue
  yy,xx=np.where(labels==k);left,right=np.percentile(xx,[3,97]);top,bottom=np.percentile(yy,[1,99]);
  if not 105<top<235 or not 245<bottom<410:continue
  hits.append(dict(left=round(left,2),right=round(right,2),top=round(top,2),bottom=round(bottom,2),gap=float(min(left-a,b-right)),off=float((left+right)/2-c),span=int(b-a),fraction=round(float(num/w/h),3),width=float(right-left),pixels=int(num)))
 return dict(valid=len(hits)==1,jaws=[a,b,y],hits=hits)

def read_jpg(path):return cv2.imdecode(np.frombuffer(path.read_bytes(),np.uint8),1)
if __name__=='__main__':
 for p in [m/'post-runs/l-probe02/s011_left.jpg',m/'post-runs/l-view03/s013_left.jpg',*m.glob('pick65_*left.jpg'),*m.glob('pick65_*right.jpg')]:print(p.name,cue(read_jpg(p)))
 f=load(m/'routes.json');a=arm_models();s=f['scene'];st=f['initial']
 for i in [0,1]:
  nm=['left_base','right_base'][i];o=s[nm];goal=f['goals'][i];
  for dx in [.010,.014,.018]:
   u=np.asarray(o['axis'])*np.sign(o['axis'][0]);dy=-.009 if not i else -.004
   pp=dict(o,center=(np.array(o['center'])+u*dx+dy*np.array([-u[1],u[0]])).tolist());q=postpath(i,pp,goal,45,.022);cl,bad=assess(s,i,pose(st['joints']),st['grips'],q,goal,a);print(nm,dx,bad,cl['approach']);
