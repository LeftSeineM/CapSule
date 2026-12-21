from reuse85_side import *
def top_face(im):
 # Two parallel pairs of long, near-orthogonal lines in the open finger gap.
 gray=cv2.cvtColor(im,cv2.COLOR_BGR2GRAY);a,b,y=fn['fingers'](gray)
 seg=cv2.createLineSegmentDetector().detect(gray)[0].reshape(-1,2,2)
 seg=seg[(seg[:,:,0].min(1)>a)&(seg[:,:,0].max(1)<b)&(seg[:,:,1].min(1)>95)&(seg[:,:,1].max(1)<413)]
 seg=seg[np.linalg.norm(seg[:,1]-seg[:,0],axis=1)>40]
 mask=np.zeros_like(gray)
 if len(seg)<4:return mask
 axis=max(seg,key=lambda z:np.linalg.norm(z[0]-z[1]));v=axis[1]-axis[0];v/=np.linalg.norm(v);basis=np.array([[v[1],-v[0]],v])
 proj=seg@basis.T
 edges=[]
 for k in (0,1):
  ok=np.abs(np.diff(proj[:,:,k],axis=1).ravel())<12
  mids=proj[ok,:,k].mean(axis=1)
  if len(mids)<2:return mask
  edges.append([min(mids),max(mids)])
 (x1,x2),(y1,y2)=edges
 if not(52<x2-x1<160 and 88<y2-y1<250):return mask
 poly=np.rint(np.array([[x1,y1],[x2,y1],[x2,y2],[x1,y2]])@basis).astype(np.int32)
 cv2.fillPoly(mask,[poly],1);return mask
fn['wood']=top_face
output={}
for i in (0,3,4,5,7,8,9,10):
 path=Path('run85-20261219-043900-'+str(i)+'left.jpg');im=cv2.imread(str(path))
 cue=fn['cue'](im);print(i,cue);output[i]=cue
 if i in (9,10):
  contours=cv2.findContours(top_face(im),cv2.RETR_EXTERNAL,cv2.CHAIN_APPROX_SIMPLE)[0]
  cv2.drawContours(im,contours,-1,(0,210,255),2);cv2.imwrite('edge85-'+str(i)+'.jpg',im)
Path('edge85.json').write_text(json.dumps(output,indent=2,default=float))
