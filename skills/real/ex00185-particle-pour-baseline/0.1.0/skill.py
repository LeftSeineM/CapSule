from pathlib import Path
import sys,json,io
import numpy as np
from scipy.optimize import least_squares
from scipy.spatial.transform import Rotation
from scipy.spatial import cKDTree
from PIL import Image
d=Path('成果展示/桌面主动扫描-85号').resolve();task=d.parent/'85号瓶中流体倒入黑碗';sys.path.insert(0,str(d))
import openpath85 as e
tag=sys.argv[1] if len(sys.argv)>1 else 'rightpour85-stage-20261221-201203'
if '/' in tag:
 run,label=tag.split('/',1)
 ready=json.loads((task/(run+'-'+label+'.json')).read_text(encoding='utf-8'))
 s=ready['readback']['joints']
 depth_file=task/(run+'-'+label+'-depth.bin')
elif tag.startswith('postdocker85-'):
 s=json.loads(next(l[7:] for l in (task/(tag+'-sdk.txt')).read_text(encoding='utf-8').splitlines() if l.startswith('JOINTS ')))
 depth_file=task/(tag+'-depth.bin')
else:
 events=[json.loads(l) for l in (task/(tag+'-events.jsonl')).read_text().splitlines()]
 row=next(x for x in reversed(events) if x['event'] in ('endpoint','after','open_accepted','stopped_readback'))
 s=row['readback']['joints']
 depth_file=task/(tag+('-stopped-depth.bin' if row['event']=='stopped_readback' else '-postmotion-depth.bin'))
e.q.update(s)
for arm in ('left','right'):
 for side in ('left','right'):
  j=e.joints[f'{arm}_arm_gripper_{side}_link'];m=j.find('mimic');e.q[j.get('name')]=float(m.get('multiplier'))*s[m.get('joint')]+float(m.get('offset'))
dep=e.fk('camera_head_front_depth_optical_frame');head=e.fk('camera_head_front_color_optical_frame')
raw=np.array(Image.open(io.BytesIO(depth_file.read_bytes()[12:])))*.001
v,u=np.where(raw>0); k=np.array(e.d['info']['depth']['k']).reshape(3,3);pts=np.c_[u,v,np.ones(len(v))]@np.linalg.inv(k).T*raw[v,u,None];pts=pts@dep[:3,:3].T+dep[:3,3]
kc=np.array(e.d['info']['color']['k']).reshape(3,3);dc=np.array(e.d['info']['color']['d'])
uv=e.cv.projectPoints((pts-head[:3,3])@head[:3,:3],np.zeros(3),np.zeros(3),kc,dc)[0].reshape(-1,2)
roi=(uv[:,0]>329)&(uv[:,0]<453)&(uv[:,1]>350)&(uv[:,1]<488)
xyz=pts[roi&(pts[:,0]>.66)&(pts[:,0]<.87)&(pts[:,1]>.15)&(pts[:,1]<.37)&(pts[:,2]>.758)&(pts[:,2]<.91)]
tree=cKDTree(xyz)
q0=np.array([s[n] for n in e.names]);pose=e.tcp(q0)
phase=sys.argv[2] if len(sys.argv)>2 else 'descend'
if phase=='small_right':
 moved=[k for k in e.mesh if k.startswith('right')]; stationary=e.left+e.body
 models={k:e.make(k) for k in moved+stationary}
 axis='right_arm_joint1';right=[f'right_arm_joint{i}' for i in range(1,7)]
 goal=[s[k] for k in right];goal[0]=-.20
 low={}
 for value in np.linspace(s[axis],goal[0],16):
  e.q[axis]=value
  for k,o in models.items():
   t=e.fk(k);o.setTransform(e.fcl.Transform(t[:3,:3],t[:3,3]))
  for i,k in enumerate(moved):
   box=e.bounds(k)
   if box[1,0]>.4:low['table']=min(low.get('table',2),float(box[0,2]-.756))
   for l in stationary+moved[:max(0,i-1)]:
    if (i==0 and l=='lift_link') or (i>=6 and l in moved[5:]):continue
    dist=e.fcl.distance(models[k],models[l],e.fcl.DistanceRequest(),e.fcl.DistanceResult())
    key=k+'/'+l;low[key]=min(low.get(key,2),dist)
 packet={'op':'move','side':'right','start':s,'target_q':goal,'stage':'small_right_arm_space','source':tag,
         'distances_m':low,'continuous':True,'rate_step_rad':.0024}
 (task/'rightpour85-small_right-checked.json').write_text(json.dumps(packet,indent=2))
 print('right arm clearance',sorted(low.items(),key=lambda r:r[1])[:6])
 raise SystemExit(0)
angles=None
def tilt_pose(angle):
 a=np.deg2rad(angle)
 turn=Rotation.from_rotvec(a*np.array([np.cos(np.deg2rad(tilt_azimuth)),-np.sin(np.deg2rad(tilt_azimuth)),0.])).as_matrix()
 fraction=np.sin(np.deg2rad(min(angle,90)))
 outlet=anchor+(pour_mouth-anchor)*fraction
 rot=turn@upright_tcp
 return outlet-rot@cap_offset_local,rot,outlet,turn[:,2]
if phase=='park_empty':
 assert .3<s['left_arm_gripper']<.82,'unexpected gripper position during empty retract'
 goal=np.array([.620,.224,.955]);R=pose[1]
elif phase in ('place_hover','place_seat','withdraw_left'):
 reference=json.loads((task/'rightpour85-stage-20261221-210125-ready8.json').read_bytes())
 old=np.array([reference['readback']['joints'][n] for n in e.names])
 drop_pose=e.tcp(old)
 R=pose[1]
 offsets={'place_hover':[0.,0.,max(.0,pose[0][2]-.817)],
          'place_seat':[0.,0.,max(.0,pose[0][2]-drop_pose[0][2]-.002)],
          'withdraw_left':[.062,0.,-.018]}
 goal=pose[0]-offsets[phase]
elif phase=='return_corridor':
 known=task/'rightpour85-stage-20261221-210125-ready9.json'
 record=json.loads(known.read_bytes());oldq=np.array([record['readback']['joints'][n] for n in e.names])
 saved=e.tcp(oldq)
 final_R=saved[1];R=pose[1]
 goal=np.array([saved[0][0],saved[0][1],.925])
 corridor=[pose[0],pose[0]+[0,0,.020],np.array([.635,pose[0][1],.945]),np.array([.635,saved[0][1],.945]),goal]
elif phase=='carry_corridor':
 R=pose[1]
 goal=np.array([.635,.015,.925])
 corridor=[pose[0],pose[0]+[-.018,0.,.095],np.array([.65,pose[0][1],.925]),goal]
elif phase in ('restart_high','restart_pregrasp','restart_insert'):
 known=task/'rightpour85-stage-20261221-203826-events.jsonl'
 record=next(row for row in map(json.loads,known.read_text().splitlines()) if row['event']=='endpoint')
 held_orientation=e.tcp([record['readback']['joints'][n] for n in e.names])[1]
 R=held_orientation
 goal=np.array({'restart_high':[.644,.230,.925],
                'restart_pregrasp':[.744,.207,.800],
                'restart_insert':[.836,.207,.800]}[phase])
elif phase=='bowl_approach':
 # Mouth offset estimated from the visible lid in the raised ready3 image,
 # backprojected at z=.948 m with the 85 head calibration.
 observed_offset=np.array([-.003,.027,.048])
 prior=task/'rightpour85-bowl_approach-checked.json'
 if prior.is_file():
  previous=json.loads(prior.read_bytes())
  cap_offset_local=np.array(previous['outlet_from_tcp'])
  R=np.array(previous['upright_tcp_rotation'])
 else:
  cap_offset_local=pose[1].T@observed_offset
  R=Rotation.from_euler('z',-30,degrees=True).as_matrix()@pose[1]
 aim=np.array([.698,-.190,.986])
 goal=aim-R@cap_offset_local
elif phase=='tilt':
 start_angle,target_angle=map(float,sys.argv[3:5])
 assert 0<=start_angle<=110 and 0<=target_angle<=110
 source=json.loads((task/'rightpour85-bowl_approach-checked.json').read_bytes())
 cap_offset_local=np.array(source['outlet_from_tcp'])
 if start_angle==0:
  upright_tcp=pose[1]
  anchor=pose[0]+upright_tcp@cap_offset_local
  pour_mouth=np.array([.702,-.229,max(.975,anchor[2])])
  tilt_azimuth=float(sys.argv[5]) if len(sys.argv)>5 else 35.
  (task/'rightpour85-tilt-reference.json').write_text(json.dumps({'upright_tcp_rotation':upright_tcp.tolist(),'anchor':anchor.tolist(),'pour_mouth':pour_mouth.tolist(),'cap_offset_local':cap_offset_local.tolist(),'source':tag,'azimuth':tilt_azimuth},indent=2))
 else:
  reference=json.loads((task/'rightpour85-tilt-reference.json').read_bytes())
  upright_tcp=np.array(reference['upright_tcp_rotation']);anchor=np.array(reference['anchor']);pour_mouth=np.array(reference['pour_mouth']);cap_offset_local=np.array(reference['cap_offset_local']);tilt_azimuth=reference.get('azimuth',35.)
 angles=np.linspace(start_angle,target_angle,max(5,int(np.ceil(abs(target_angle-start_angle)/4))+1))
 goal,R,_,_=tilt_pose(target_angle)
elif phase in ('level','raise','insert','proof','trim','near','close','nudge','raise2','reopen','advance','snug','lift_clear','retract_hold','cross_hold'):
 shift={'level':[.040,.240-pose[0][1],0.],'raise':[0.,0.,.010],
        'insert':[.025,.244-pose[0][1],0.],'proof':[0.,0.,.022],
        'trim':[0.,0.,.800-pose[0][2]],'near':[.018,.238-pose[0][1],0.],
        'nudge':[.010,.231-pose[0][1],0.],'close':[0.,0.,0.],
        'raise2':[0.,0.,.018],'reopen':[0.,0.,0.],'snug':[0.,0.,0.],
        'advance':[float(sys.argv[3]) if len(sys.argv)>3 else .05,0.,0.],
        'lift_clear':[-.015,0.,.080],
        'retract_hold':[.675-pose[0][0],0.,max(0.,.905-pose[0][2])],
        'cross_hold':[.638-pose[0][0],.015-pose[0][1],max(0.,.910-pose[0][2])]}[phase]
 goal=pose[0]+shift
 R=pose[1]
else:
 goal=np.array({'forward':[.706,.253,.807],'descend':[.648,.249,.845],
                'align':[.750,.238,.804]}[phase])
 R=Rotation.from_euler('y',17,degrees=True).as_matrix()
def ik(p,r,seed):
 def err(q):
  t,a=e.tcp(q);return np.r_[t-p,.15*Rotation.from_matrix(a@r.T).as_rotvec()]
 f=least_squares(err,seed,bounds=(e.lo+1e-6,e.hi-1e-6),max_nfev=160,gtol=1e-9)
 if np.linalg.norm(err(f.x))>.002:raise RuntimeError(f'no IK {p}')
 return f.x
from scipy.spatial.transform import Slerp
slerp=Slerp([0,1],Rotation.from_matrix([pose[1],R]))
qs=[q0]
if phase=='return_corridor':
 from scipy.spatial.transform import Slerp
 for i,(start,finish) in enumerate(zip(corridor,corridor[1:])):
  count=max(4,int(np.ceil(np.linalg.norm(finish-start)/.010))+1)
  rotations=Slerp([0,1],Rotation.from_matrix([R,final_R])) if i==2 else None
  for f in np.linspace(0,1,count)[1:]:
   rotation=rotations(f).as_matrix() if rotations else (final_R if i>2 else R)
   qs.append(ik((1-f)*start+f*finish,rotation,qs[-1]))
elif phase=='carry_corridor':
 for start,finish in zip(corridor,corridor[1:]):
  count=max(4,int(np.ceil(np.linalg.norm(finish-start)/.010))+1)
  for f in np.linspace(0,1,count)[1:]:qs.append(ik((1-f)*start+f*finish,R,qs[-1]))
 assert min(e.tcp(row)[0][2] for row in qs[len(qs)//2:])>.90,'held transfer is too low'
elif phase=='tilt':
 nominal,nomr,_,_=tilt_pose(start_angle)
 pos_residual=pose[0]-nominal
 rot_residual=Rotation.from_matrix(pose[1]@nomr.T).as_rotvec()
 assert np.linalg.norm(pos_residual)<.025 and np.linalg.norm(rot_residual)<.12,'tilt reference no longer matches'
 payload_min=1.
 for a,f in zip(angles,np.linspace(0,1,len(angles))):
  pos,rot,outlet,up=tilt_pose(a)
  # Lower envelope of the bottle body from its mouth, radius, and measured axis.
  bottom=outlet[2]-.106*max(up[2],0.)-.033*np.sqrt(max(0.,1-up[2]**2))
  lid_bound=outlet[2]-.048
  payload_min=min(payload_min,bottom,lid_bound)
  if f>0:qs.append(ik(pos+pos_residual*(1-f),Rotation.from_rotvec(rot_residual*(1-f)).as_matrix()@rot,qs[-1]))
 assert payload_min>.855,'held bottle envelope too low at bowl'
elif phase not in ('close','reopen','snug'):
 spacing=.008 if phase in ('cross_hold','retract_hold','lift_clear','bowl_approach','restart_high','restart_pregrasp','park_empty') else .004
 n=max(7,int(np.ceil(np.linalg.norm(goal-pose[0])/spacing))+1)
 for f in np.linspace(0,1,n)[1:]:qs.append(ik((1-f)*pose[0]+f*goal,slerp(f).as_matrix(),qs[-1]))
if phase=='park_empty':
 original=json.loads(next(l[7:] for l in (task/'postdocker85-20261221-195825-sdk.txt').read_text(encoding='utf-8').splitlines() if l.startswith('JOINTS ')))
 home=np.array([original[n] for n in e.names])
 qs.extend(np.linspace(qs[-1],home,25)[1:])
 goal=e.tcp(home)[0]
right=[k for k in e.mesh if k.startswith('right')]
objects={**e.objects,**{k:e.make(k) for k in right}}
if phase in ('bowl_approach','tilt','restart_high','return_corridor'):
 # Head RGB-D rim estimate at (0.70, -0.203) and z≈.826 in the 85 base frame.
 # Keep a slightly enlarged tapered solid envelope for arm clearance.
 polar=np.linspace(0,2*np.pi,40,endpoint=False)
 rings=np.concatenate([np.c_[.735+radius*np.cos(polar),-.240+radius*np.sin(polar),np.full(len(polar),height)]
                       for radius,height in [(.040,.741),(.076,.817),(.080,.835)]])
 bowl_mesh=e.trimesh.convex.convex_hull(rings)
 model=e.fcl.BVHModel()
 model.beginModel(len(bowl_mesh.faces),len(bowl_mesh.vertices))
 model.addSubModel(np.asarray(bowl_mesh.vertices),np.asarray(bowl_mesh.faces,dtype=np.int32))
 model.endModel()
 bowl_shape=e.fcl.CollisionObject(model)
else:
 bowl_shape=None
def inspect(rows):
 distances={};tip=[]; cloud=1.;ground=1.;xhigh=-1.
 for q,grip in rows:
  e.grip(grip);tip.append(e.tcp(q)[0].tolist())
  for k,o in objects.items():
   t=e.fk(k);o.setTransform(e.fcl.Transform(t[:3,:3],t[:3,3]))
  for i,k in enumerate(e.left):
   t=e.fk(k);p=e.mesh[k]@t[:3,:3].T+t[:3,3]
   if phase not in ('proof','close','snug','lift_clear','retract_hold','cross_hold','bowl_approach','tilt','carry_corridor','return_corridor','place_hover','place_seat') or k not in ('left_arm_gripper_left_link','left_arm_gripper_right_link'):
    cloud=min(cloud,float(tree.query(p)[0].min()))
   if p[:,0].max()>.4:ground=min(ground,float(p[p[:,0]>.4,2].min()-.756))
   xhigh=max(xhigh,float(p[:,0].max()))
   for l in e.body+e.left[:max(0,i-1)]+right:
    if (i==0 and l=='lift_link') or (i>=6 and l in e.left[5:]):continue
    dist=e.fcl.distance(objects[k],objects[l],e.fcl.DistanceRequest(),e.fcl.DistanceResult())
    distances[k+'/'+l]=min(distances.get(k+'/'+l,2),dist)
   if bowl_shape is not None:
    result=e.fcl.CollisionResult()
    collision=e.fcl.collide(objects[k],bowl_shape,e.fcl.CollisionRequest(),result)
    dist=0. if collision else e.fcl.distance(objects[k],bowl_shape,e.fcl.DistanceRequest(),e.fcl.DistanceResult())
    distances[k+'/black_bowl']=min(distances.get(k+'/black_bowl',2),dist)
 distances.update(table=ground,bottle_depth=cloud)
 print('clearance',sorted(distances.items(),key=lambda i:i[1])[:8], 'x_max',xhigh,'tip',tip[-1],flush=True)
 return distances
print('initial TCP',pose[0], 'bottle cloud',len(xyz),flush=True)
if phase in ('close','snug'):
 if phase=='close':
  assert .68<s['left_arm_gripper']<.82
  close_target=float(sys.argv[3]) if len(sys.argv)>3 else .50
  assert .34<=close_target<=.55
 else:
  assert .47<s['left_arm_gripper']<.55
  close_target=.43
 distances=inspect([(q0,v) for v in np.linspace(s['left_arm_gripper'],close_target,13)])
 packet={'op':phase,'target_q':q0.tolist(),'start':s,'source':tag,'distances_m':distances,'grip_target':close_target}
 (task/('rightpour85-'+phase+'-checked.json')).write_text(json.dumps(packet,indent=2))
 raise SystemExit(0)
if s['left_arm_gripper']<.05 or phase=='reopen':
 opening=inspect([(q0,v) for v in np.linspace(s['left_arm_gripper'],.79,13)])
 (task/'rightpour85-open-check.json').write_text(json.dumps({'op':'open','target_q':q0.tolist(),'start':s,'source':tag,'distances_m':opening,'grip_target':.79},indent=2))
 if phase=='reopen':raise SystemExit(0)
descent=inspect([(q,s['left_arm_gripper']) for q in qs])
if s['left_arm_gripper']>.68 or phase in ('proof','lift_clear','retract_hold','cross_hold','bowl_approach','tilt','restart_high','carry_corridor','return_corridor','place_hover','place_seat','park_empty'):
 label={'forward':'left_forward_pregrasp','descend':'left_descend_outside','align':'left_align_near_bottle','level':'left_level_forward',
        'raise':'left_raise_10mm','insert':'left_horizontal_insert','proof':'left_proof_lift_22mm',
        'trim':'left_restore_grasp_height','near':'left_final_level_approach','nudge':'left_last_insert',
        'raise2':'left_raise_for_body_alignment','advance':'left_level_advance',
        'lift_clear':'left_lift_held_bottle_clear','retract_hold':'left_retract_holding_bottle',
        'cross_hold':'left_cross_toward_bowl','bowl_approach':'left_align_bottle_above_bowl','tilt':'left_rightward_tilt',
        'restart_high':'left_return_above_bottle','restart_pregrasp':'left_open_approach_bottle',
        'restart_insert':'left_level_insert_for_grasp','carry_corridor':'left_raise_retract_cross_holding',
        'return_corridor':'left_return_held_to_source','place_hover':'left_place_hover','place_seat':'left_place_seat','withdraw_left':'left_withdraw_after_release',
        'park_empty':'left_empty_retract_before_homing'}[phase]
 output='rightpour85-'+phase+'-checked.json'
 packet={'op':'move','stage':label,'nodes':np.array(qs).tolist(),'target_q':qs[-1].tolist(),'goal':goal.tolist(),'start':s,'source':tag,'distances_m':descent}
 if phase.startswith('restart_') or phase in ('carry_corridor','bowl_approach','tilt','return_corridor','park_empty'):packet['continuous']=True
 if phase=='bowl_approach':packet.update(outlet_at_target=aim.tolist(),outlet_from_tcp=cap_offset_local.tolist(),upright_tcp_rotation=R.tolist())
 if phase=='tilt':
  packet['distances_m']['payload_above_rim']=payload_min-.835
  packet.update(start_angle_deg=start_angle,target_angle_deg=target_angle,estimated_mouth=tilt_pose(target_angle)[2].tolist())
 if phase in ('level','raise','insert','proof','trim','near','nudge','raise2','advance','lift_clear','retract_hold','cross_hold','carry_corridor'):
  # Waist stays held. Export the measured 85 FK chain for in-segment height readback.
  links=[];link='left_arm_gripper_base_link'
  while link!='base_link':
   joint=e.joints[link];name=joint.get('name');parent=joint.find('parent').get('link')
   if name in e.names:
    local=np.eye(4);origin=joint.find('origin')
    if origin is not None:
     local[:3,3]=np.fromstring(origin.get('xyz','0 0 0'),sep=' ')
     local[:3,:3]=Rotation.from_euler('xyz',np.fromstring(origin.get('rpy','0 0 0'),sep=' ')).as_matrix()
    axis=np.fromstring(joint.find('axis').get('xyz'),sep=' ').tolist()
   else:
    local=np.linalg.inv(e.fk(parent))@e.fk(link);axis=None
   links.append({'local':local.tolist(),'axis':axis,'joint':name});link=parent
  packet.update(fk_chain=links[::-1],tip_offset=[.217,0.,-.01],measured_start_tcp=pose[0].tolist())
 (task/output).write_text(json.dumps(packet,indent=2))

