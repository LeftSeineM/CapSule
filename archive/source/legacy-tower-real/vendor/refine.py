from across import *

def geometry_live(arms,s,b):
 axis=np.array(b['axis_xy']);center=np.array(b['center_xy_m']);z=b['top_z_m'];f=b['table']['table_z_m'];out=[]
 for i,v in enumerate(pose(s['q'])):
  tcp,rot=fk(i,v);_,links=arms[i].fk(v,s['grips'][i]);fingers=[]
  for k,vert in arms[i].mesh.items():
   if not k.endswith(('gripper_left_link','gripper_right_link')):continue
   xyz=geometry.pt(links[k],vert);proj=(xyz[:,:2]-center)@np.array([axis[1],-axis[0]]);zone=xyz[:,2]<np.min(xyz[:,2])+.022
   fingers.append([float(xyz[:,2].min()-f),float(np.min(abs(proj[zone]))-.033)])
  out.append(dict(tcp=tcp.tolist(),fingers=fingers,side=i))
 return out

def run2(run,previous):
 l=ViewLink(run,'both',server_script=FAULT_DIR/'view_sdk_resume.py');arms=arm_models()
 try:
  l.start();old=load(m/'post-runs'/previous/'near1.json');s=l.state_payload();q=pose(s['q']);need(np.max(abs(q-pose(old['angles'])))<.009,'changed start')
  b=old['board'];sc=load(m/'bridge_paths.json')['scene'];
  for k,v in sc.items():v['dims']=(np.asarray(v['dims'])+[.018,.018,.005]).tolist()
  sc['roof_zone']=dict(center=[.66,-.48],axis=[1.,0.],dims=[.20,.13,.10],support_z=.754)
  now=read_pair(l,b,'pre');need(np.max(abs(pose(now['angles'])-q))<.005,'moving');targets=[]
  for i,side in enumerate(['left','right']):
   meas=now['measurements'][side]['main'];cue=meas.get('pixel_cue');need(cue and meas['action']=='measured' and cue['center_px']*(-1 if i==0 else 1)>12,'review image')
   pt,rot=fk(i,q[i]);offset=meas['target']['center'][0]-meas['source']['center'][0];need(0<offset<.022,'observation disagreement');delta=min(.009,abs(cue['center_px'])*.00028,.85*offset);targets.append(solve(i,pt+[delta,0,.0005],rot,q[i]))
  t=np.asarray(targets);need(np.max(abs(t-q))<.095 and max(abs(t[:,5]))<1.74,'step too large');print(audit(arms,sc,s,[q,t]));print('delta',t-q,flush=True)
  try:checked_move(l,arms,sc,t,.10,'refine_across')
  finally:
   if not l.terminal:
    for n in range(2):read_pair(l,b,'near'+str(n));time.sleep(.15)
    actual=l.state_payload();geom=geometry_live(arms,actual,b);l.note('finger_geometry',measurement=geom);print(geom)
 finally:
  if hasattr(l,'session'):l.finish()
if __name__=='__main__':run2(sys.argv[1],sys.argv[2])
