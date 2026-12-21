from grasp_post import *
from tower_signals import parts_at
from scipy.spatial.transform import Rotation

def at_table(rt,o,goal):
 frames=raw(o);dep=decode_depth(frames['depth']);geom=depth_geometry(dep);xyz=(geom.origin+geom.rays*dep[:,:,None])/1000
 xy=xyz[:,:,:2];mask=(np.linalg.norm(xy-np.array(goal),axis=2)<.035)&(dep>0);zz=xyz[mask,2]
 return dict(table=int((abs(zz-rt.floor)<.008).sum()),top=int((abs(zz-rt.floor-.038)<.008).sum()))

def verify(rt):
 samples=[]
 for _ in range(4):
  o=rt.l.observe();frames=raw(o); floor,obs=inventory(frames['head'],decode_depth(frames['depth'])); posts=[x for x in obs if x['kind']=='post' and mm(x['center'],rt.goal)<.018*1000]; old=at_table(rt,o,rt.obj['center']);new=at_table(rt,o,rt.goal)
  rt.l.note('verify',seq=o['seq'],candidates=obs,source=old,destination=new)
  if len(posts)==1 and new['top']>55 and old['table']>65 and old['top']<25 and abs(posts[0]['axis'][0])>math.cos(math.radians(12)) and o['state']['grips'][rt.i]>.675:
   samples.append(posts[0])
  if len(samples)>=2 and mm(samples[-1]['center'],samples[-2]['center'])<6:break
  time.sleep(.18)
 result=dict(verified=len(samples)>=2 and mm(samples[-1]['center'],samples[-2]['center'])<6,posts=samples,goal=rt.goal)
 print('after withdrawal',result,flush=True);(rt.l.root/'outcome.json').write_text(dump(result),encoding='utf8');return result

def post_at_goal(rt,before,lifted,guard):
 i=rt.i;name=rt.name
 # Shift the goal by the signed longitudinal grasp station, keeping the table target fixed.
 dx=rt.dx
 safe_goal=[rt.goal[0]+dx,rt.goal[1]]
 axis=np.array(rt.obj['axis'])*np.sign(rt.obj['axis'][0]);start=np.array(rt.obj['center'])+axis*dx+rt.dy*np.array([-axis[1],axis[0]])
 src=dict(rt.obj,center=start.tolist());q=postpath(i,src,safe_goal,45,rt.h)
 clear,blocked=assess(rt.scene,i,rt.q0,rt.start['grips'],q,safe_goal,rt.arms);need(not blocked,'changed transfer path '+str(blocked));payload_clear(rt,q,rt.obj)
 rt.l.note('checked_carry',goal=safe_goal,mesh=clear)
 rt.motion(q[4:13],.35,'carry',[name],guard)
 h,im=snapshot(rt,'above_goal');h2,im2=snapshot(rt,'above_check')
 need(holdpair(h,h2) and abs(h2['grip']-before['grip'])<.023 and abs(h2['top']-lifted['top'])<24 and abs(h2['off']-lifted['off'])<15,'load changed during transfer')
 rt.motion(q[13:15],.2,'seat',[name],guard)
 a,_=snapshot(rt,'seat');b,_=snapshot(rt,'seat_check')
 # Independent object-height evidence from head depth while the fingers are still closed.
 need(holdpair(a,b) and mm(b['tcp'][:2],safe_goal)<18 and abs(b['jaw_z']-before['jaw_z'])<.009 and abs(b['top']-before['top'])<22 and b['dest_points']['post']>=30 and a['dest_points']['post']>=30,'review support at desk')
 rt.scene[name]=dict(rt.obj,center=rt.goal,axis=[1.,0.]);rt.gripper(.79,'release',[name]);p,_=snapshot(rt,'open_check');need(p['grip']>.675,'release not confirmed')
 rt.motion(q[15:],.28,'withdraw');rt.l.observe();rt.motion([rt.q0[i]],.48,'park');return verify(rt)

def run(run_id,side):
 arms=arm_models();l=Link(run_id,side);rt=None
 try:
  l.start();first,ctx=observed_pair(l);scene=split(ctx['candidates']);goals=[[.69,.15],[.69,-.15]]
  if side=='right':
   left=scene['left_base']['center'];need(mm(left,goals[0])<22,'left base not confirmed');goals=[left,[left[0],left[1]-.30]]
  rt=Route(l,arms,first,ctx,goals)
  o=l.observe();area=at_table(rt,o,rt.goal);need(area['table']>110 and area['top']<20,'table area unknown');l.note('support_before',area=area)
  b,c,guard=trial(rt);post_at_goal(rt,b,c,guard)
 except Exception as err:
  l.note('halt',reason=str(err));print('HALT',err,flush=True)
  if hasattr(l,'session'):
   try:l.observe()
   except Exception:pass
  raise
 finally:
  if rt:rt.close()
  if hasattr(l,'session'):l.finish()
if __name__=='__main__':run(sys.argv[1],sys.argv[2])
