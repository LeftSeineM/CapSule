from reuse85_side import *
def top_face(im):
 # Two parallel pairs of long, near-orthogonal lines in the open finger gap.
 gray=cv2.cvtColor(im,cv2.COLOR_BGR2GRAY);a,b,y=fn['fingers'](gray)
 seg=cv2.createLineSegmentDetector().detect(gray)[0].reshape(-1,2,2)
 seg=seg[(seg[:,:,0].min(1)>a)&(seg[:,:,0].max(1)<b)&(seg[:,:,1].min(1)>95)&(seg[:,:,1].max(1)<413)]
 seg=seg[np.linalg.norm(seg[:,1]-seg[:,0],axis=1)>25]
 mask=np.zeros_like(gray)
 if len(seg)<4:return mask
 best=None
 for axis in seg:
  v=axis[1]-axis[0];length=np.linalg.norm(v)
  if length<80 or abs(v[1])<abs(v[0]):continue
  if v[1]<0:v=-v
  v=v/length;basis=np.array([[v[1],-v[0]],v])
  proj=seg@basis.T
  cross=proj[(abs(proj[:,1,1]-proj[:,0,1])<.14*abs(proj[:,1,0]-proj[:,0,0]))]
  if len(cross)<2:continue
  ends=axis@basis.T
  ends=ends[ends[:,1].argsort()]
  x=ends[:,0].mean()
  near=[]
  for pt in ends:
   near.append([line for line in cross if abs(line[:,1].mean()-pt[1])<10 and np.min(abs(line[:,0]-x))<30])
  if not all(near):continue
  for first in near[0]:
   for last in near[1]:
    edge=max([first,last],key=lambda a:np.ptp(a[:,0]))
    x2=edge[np.argmax(abs(edge[:,0]-x)),0];width=abs(x2-x)
    if not 45<width<170 or not 1.2<length/width<2.6:continue
    y1,y2=first[:,1].mean(),last[:,1].mean()
    poly=np.rint(np.array([[x,y1],[x2,y1],[x2,y2],[x,y2]])@basis).astype(np.int32)
    if poly[:,0].min()<=a or poly[:,0].max()>=b:continue
    if not np.any((abs(proj[:,:,0].mean(axis=1)-x2)<12)&(np.abs(proj[:,0,1]-proj[:,1,1])>length*.30)):continue
    score=length+np.ptp(first[:,0])+np.ptp(last[:,0])
    if best is None or score>best[0]:best=(score,poly)
 if best is None:return mask
 poly=best[1]
 cv2.fillPoly(mask,[poly],1);return mask
fn['wood']=top_face
output={}
for i in (0,3,4,5,7,8,9,10):
 path=Path('run85-20261219-043900-'+str(i)+'left.jpg');im=cv2.imread(str(path))
 cue=fn['cue'](im);print(i,cue);output[i]=cue
 if i in (9,10):
  contours=cv2.findContours(top_face(im),cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]
  cv2.drawContours(im,contours,-1,(0,210,255),2);cv2.imwrite('corner85-'+str(i)+'.jpg',im)
Path('corner85.json').write_text(json.dumps(output,indent=2,default=float))
