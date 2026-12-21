from pathlib import Path
exec(Path(__file__).with_name('depth_guard85.py').read_text().split(' for n,l,t,r,b')[0]+' return xyz,x,y,ok,im\n')
out=[]
for i in [6,7,8]:
 a=current(i);p,r=tcp(a)
 xyz,x,y,ok,im=examine(i)
 roi=ok&(x>=313)&(x<=339)&(y>=399)&(y<=410)
 tab=ok&(((x>364)&(x<435)&(y>374)&(y<456))|((x>247)&(x<300)&(y>425)&(y<473))|((x>=310)&(x<360)&(y>452)&(y<488)))
 field=xyz[tab]
 A=np.c_[field[:,:2],np.ones(len(field))]
 b=field[:,2]
 keep=abs(b-.756)<.025
 for _ in range(3):
  coef=np.linalg.lstsq(A[keep],b[keep],rcond=None)[0];keep=abs(b-A@coef)<.007
 height=xyz[roi,2];local=np.median(xyz[roi,:2],0)
 ztab=np.r_[local,1]@coef
 mins=[bounds(k)[0,2] for k in tips]
 row=dict(frame=i,top_points=int(roi.sum()),top_mm_p10_50_90=np.percentile(height,[10,50,90])*1000,table_mm=ztab*1000,table_points=int(keep.sum()),finger_low_mm=np.array(mins)*1000,estimated_gap_mm=(np.array(mins)-np.median(height))*1000,estimate_only=True)
 print(row);out.append(row)
Path('height85-check.json').write_text(json.dumps(out,default=lambda x:x.tolist(),indent=2))
