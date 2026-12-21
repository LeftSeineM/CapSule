from wrist85 import *
fit=json.load(open('wrist85_sensitivity.json')); rows=[]
for cx,dy,err,delta,x in fit:
 X,Y,ang,f,rx,ry=x;T=cam(13);tt=T.copy();tt[:3,3]+=T[:3,:3]@np.array([0,dy,0]);tt[:3,:3]=T[:3,:3]@R.from_rotvec([rx,ry,0]).as_matrix()
 uv=xy(tt,g[None,:])*f+[cx,240]
 rows.append(dict(cx=cx,dy=dy,rms=err,tip_uv=uv[0].tolist(),approx_tip_error_px=np.linalg.norm(uv-[314,266]),offset=delta))
st=[]
for i in [13,14]:
 cam(i);st.append(tcp([q[k] for k in names])[0])
print('tip movement mm',1000*(st[1]-st[0]))
print('tip errors',[round(r['approx_tip_error_px'],1) for r in rows])
Path('tip_check85.json').write_text(json.dumps(dict(sensitivity=rows,tips=[r.tolist() for r in st]),indent=2))
for x in ([.72,.35,.77],[.745,.371,.77]):
 for deg in (65,75,85):
  rot=R.from_euler('zyx',[0,deg,0],degrees=True).as_matrix()
  rot=R.from_euler('z',.26).as_matrix()@rot
  def err(z):
   v,r=tcp(z);return np.r_[v-x,.16*R.from_matrix(r@rot.T).as_rotvec()]
  res=least_squares(err,[.18,2.13,-1.94,.95,-.07,.16],bounds=(lo+.01,hi-.01))
  print(x,deg,res.x.round(3),np.linalg.norm(err(res.x)[:3])*1000)
