import sys;sys.path.insert(0,'.tmp/prove65-new0821/onecmd');from tower26 import *
from robot import basis
obj=load(m/'bridge_paths.json')['scene']['cap'];ax=np.array(obj['axis']);dest=load(HERE/'preview25.json')[-2]['goal'];angle=np.arctan2(*dest['axis'][::-1])-np.arctan2(*ax[::-1]);seed=np.array([.04,2.25,-1.31,-.04,.41,-.15]);
for deg in [44,40,36,32,48,52,56,60]:
 for psi in [0,12,24,-12,36,48]:
  for turn in [angle-np.pi,angle]:
   d=np.deg2rad(deg);yaw=np.deg2rad(psi);approach=np.array([np.sin(d)*np.cos(yaw),np.sin(d)*np.sin(yaw),-np.cos(d)]);R=basis(approach,np.r_[-ax[1],ax[0],0]);start=np.r_[obj['center'],obj['support_z']+.014];goal=np.array(dest['center'])+[0,0,.0158];high=goal[2]+.048
   waypoints=[(start-approach*.078,R),(start,R),(start+[0,0,.042],R),(np.r_[start[:2],high],R)]
   for f in np.linspace(0,1,17)[1:]:
    rot=Rotation.from_euler('z',turn*f).as_matrix()@R;waypoints.append((np.r_[start[:2]+f*(goal[:2]-start[:2]),high],rot))
   waypoints.extend([(goal,rot),(goal+[0,0,.04],rot)])
   route=[];last=seed
   try:
    for target,rot in waypoints:
     q=solve(0,target,rot,last);need(abs(q[5])<1.745 and (not route or np.max(abs(q-last))<.76),'bounds');route.append(q);last=q
   except (RuntimeError,ValueError):continue
   candidate=dict(preview_only=True,stage='cap',tilt_deg=deg,yaw_deg=psi,turn_rad=turn,joint6_peak_rad=float(np.max(abs(np.array(route)[:,5]))),ik_samples=len(route),collision_checked=False,grasp_checked=False);print(candidate);(HERE/'cap25.json').write_text(dump(candidate),encoding='utf8');raise SystemExit
print('no option')
