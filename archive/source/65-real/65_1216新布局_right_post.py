from unload import *

def new_goals(first,ctx):
 a,b=[split(v['candidates'])['left_base'] for v in (first,ctx)]
 xy=np.mean([a['center'],b['center']],axis=0)
 need(mm(a['center'],b['center'])<6 and mm(xy,[.689,.175])<6 and all(abs(t['axis'][0])>.975 for t in (a,b)),'left reference unstable')
 return [xy.tolist(),[float(xy[0]),float(xy[1]-.30)]]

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
 rt.dest=safe_goal;rt.sit=b;rt.q=q
 need(holdpair(a,b) and abs(a['jaw_z']-b['jaw_z'])<.002,'unstable at table')
 return release(rt)

def relocalize(l):
 good=[]
 for _ in range(8):
  c,o=initial(l);obs=c['candidates']
  if not any(x['kind']=='cap' for x in obs) and c['state']['grips'][0]>.68:
   obs.append(dict(load(m/'routes.json')['scene']['cap'],method='occlusion_envelope',dims=[.118,.068,.028]))
  if not all(sum(x['kind']=='post' and sign*x['center'][1]>0 for x in obs)==2 for sign in [-1,1]) or not all(sum(x['kind']==t for x in obs)==1 for t in ['cap','long','short']):continue
  a=split(obs)['left_base'];dep=decode_depth(raw(o)['depth']);patches=depth_patches(dep,1000*(c['table_m']+.038),30)
  pts=[x for x in patches if mm(np.asarray(x['center'])/1000,a['center'])<15 and x['pixels']>=45]
  l.note('left_anchor',rgbd=a,depth=pts)
  if len(pts)!=1 or abs(a['axis'][0])<=.975:continue
  for prior in reversed(good):
   try:new_goals(prior,c);verify_objects(split(prior['candidates']),split(obs))
   except RuntimeError:continue
   return prior,c
  good.append(c)
 raise RuntimeError('need more consistent support evidence')

def go():
 l=Link(sys.argv[1],'right');arms=arm_models();rt=None
 try:
  l.start();first,ctx=relocalize(l);goals=new_goals(first,ctx);print('new goals',goals)
  rt=Route(l,arms,first,ctx,goals);o=l.observe();area=at_table(rt,o,rt.goal);need(area['table']>110 and area['top']<20,'table area unknown');l.note('support_before',area=area)
  b,c,guard=trial(rt);rt.support=area;rt.before=b
  post_at_goal(rt,b,c,guard)
 except Exception as err:
  l.note('halt',reason=str(err));print('HALT',err,flush=True)
  if hasattr(l,'session'):
   try:l.observe()
   except Exception:pass
  raise
 finally:
  if rt:rt.close()
  if hasattr(l,'session'):l.finish()
if __name__=='__main__':go()
