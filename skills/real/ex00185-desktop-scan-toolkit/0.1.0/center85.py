from openpath85 import *
import ast,sys,hashlib
run='run85-20261219-042109-'
def locate(i):
 j=json.load(open(run+str(i)+'.json'))['state']['joints'];q.update(j);grip(j['left_arm_gripper'])
 s=np.array([j[k] for k in names])
 src=Path('reset_replan85.py').read_text();ns={'np':np,'cv2':cv,'Path':Path,'ast':ast,'hashlib':hashlib}
 exec(src[src.index('sources={}'):src.index('report={}')],ns)
 im=cv.imread(run+str(i)+'left.jpg');print(ns['ns']['cue'](im))
 gray=cv.cvtColor(im,cv.COLOR_BGR2GRAY)
 jaw=ns['ns']['fingers'](gray)
 # Detect the light top face between jaw inner edges, independent of the brown table.
 hsv=cv.cvtColor(im,cv.COLOR_BGR2HSV)
 mask=cv.inRange(hsv,(0,0,170),(179,75,255));mask[:110]=0;mask[355:]=0;mask[:,:205]=0;mask[:,410:]=0
 cc=cv.findContours(cv.morphologyEx(mask,cv.MORPH_OPEN,np.ones((5,5),'uint8')),cv.RETR_EXTERNAL,cv.CHAIN_APPROX_SIMPLE)[0]
 for c in cc:
  if cv.contourArea(c)<1000:continue
  rect=cv.minAreaRect(c);print('face',rect,cv.contourArea(c),'off',rect[0][0]-np.mean(jaw[:2]))
 return s
if __name__=='__main__':
 i=int(sys.argv[1]);s=locate(i);v,r=tcp(s);print('actual',v)
 for dy in [.012,.016]:
  goal=v+[0,dy,0]
  def err(a):
   p,b=tcp(a);return np.r_[p-goal,.15*R.from_matrix(b@r.T).as_rotvec()]
  a=least_squares(err,s,bounds=(lo+.001,hi-.001)).x
  print(dy,a.round(6),err(a).round(5))
  if dy==.012:
   rep=validate(np.linspace(s,a,9));Path('offset85-'+str(i)+'.json').write_text(json.dumps(dict(target=a.tolist(),sweep=rep),indent=2))

