from scene import *
hist=load('history.json')['lower4'];pose0=hist['pose']
assert hashlib.sha256(Path('lower4_final_depth.bin').read_bytes()).hexdigest()==hist['frames']['depth']['sha256']
tree={**static,**tf}
for k,axis in [('pitch','y'),('yaw','z')]:
 key='head_'+k+'_link';tree[key]=tree[key][:2]+[R.from_euler(axis,pose0['head_'+k+'_rad']).as_quat()]
old=chain(tree)['depth'];z0=depth('lower4_final_')
vv,uu=np.where(z0>0);pp=(np.stack([uu,vv,np.ones(len(uu))],1)@np.linalg.inv(K('depth')).T)*z0[vv,uu,None]*.001
pix=cv.projectPoints(pp,cv.Rodrigues(T[:3,:3])[0],T[:3,3],K('color'),D)[0].reshape(-1,2).round().astype(int)
xx,yy=pix.T;valid=(xx>=0)&(xx<1280)&(yy>=0)&(yy<720)
qq=pp@old[:3,:3].T+old[:3,3];hh=1000*(qq[:,2]-np.c_[qq[:,:2],np.ones(len(qq))]@coef)
ref=label(hold);pr=cv.imread('pred.png',-1)
def measure(mask):
 ok=valid&(hh>3)&(hh<60);ok[ok]=mask[yy[ok],xx[ok]]
 if ok.sum()<20:return None
 q=qq[ok];xy,wh,ang=box(q);h=np.percentile(hh[ok],90)
 return np.r_[xy,np.r_[xy,1000]@coef+h/2],ang,np.median(pp[ok,2])*1000
details=[]
for rec in load('benchmark.json')['metrics']:
 i=rec['id'];r=measure(ref==i);m=measure(pr==rec['best'])
 if r is None or m is None:continue
 obj=out['obj%02d'%i]
 details.append(dict(id=i,pass_iou=bool(rec['iou']>=.5),cross_center_mm=np.linalg.norm(r[0]-obj['visible_center_mm']),mask_center_mm=np.linalg.norm(r[0]-m[0]),mask_axis_deg=abs((r[1]-m[1]+90)%180-90),mask_depth_mm=abs(r[2]-m[2])))
keep0=valid&(abs(hh)<20);keep0[keep0]=ref[yy[keep0],xx[keep0]]==0
ds=cKDTree(Q[good]).query(qq[keep0])[0]*1000
save('comparison',dict(details=details,nearest_mm_p50_p95=np.percentile(ds[ds<15],[50,95]),overlap_under_15mm=np.mean(ds<15),old_transform=old))
print([[round(float(i),2) for i in r.values()] for r in details]);print(np.median([list(r.values()) for r in details],0));print(np.percentile(ds[ds<15],[50,95]),np.mean(ds<15))
