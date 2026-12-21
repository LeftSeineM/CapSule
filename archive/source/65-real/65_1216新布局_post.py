from station_live import *
from align_vision import grasp_review,grasp_candidate
from align_multiview import extra_edges
from robot import DIMS
from tower_perception import depth_geometry
from align_contact import contact_veto

def pose(q):return np.array(q,dtype=float).reshape(2,6)
def mm(a,b):return float(np.linalg.norm(np.subtract(a,b))*1000)
def checked(arms,scene,i,q,ws,ignore=()):
 floor=scene['long']['support_z']; env=dict(scene,right_edge=dict(center=[.664,-.485],axis=[1.,0.],dims=[.19,.105,.10],support_z=floor))
 report=screen(arms,np.array(q),np.array(ws),dict(floor=floor,objects=env),set(ignore));need(not report['conflicts'],str(report));return report

def verify_objects(a,b):
 need(set(a)==set(b) and {'left_base','right_base','long','short','cap'}<=set(a),'changed object set')
 for name in a:
  need(mm(a[name]['center'],b[name]['center'])<13 and abs(a[name]['support_z']-b[name]['support_z'])<.006,'refresh '+name)

def observe_review(obs,cycle,side,top):
 frames=raw(obs);state=obs['state'];j=state['positions'];dep=decode_depth(frames['depth']);sample=image_measure(frames[side],j,side,top,'post');facts=dict(side=side,wrist_measurements={side:sample},align_frames=frames,align_joints=j,q=state['q'])
 report=cycle.local_review(cycle.plan.queue[0],'align',facts,dep)
 return dict(action=report.get('action'),reason=report.get('reason'),measurement=sample,review=report,extra=extra_edges(frames[side],j,side,top,DIMS['post']))

class Route:
 def __init__(self,l,arms,first,ctx,goals,tilt=45,h=.022):
  self.l=l;self.arms=arms;self.i=i=int(l.arm=='right');self.name=l.arm+'_base';self.side=l.arm;self.goal=goals[i];self.ctx=ctx
  self.scene=scene=split(ctx['candidates']);verify_objects(split(first['candidates']),scene)
  self.start=s=ctx['state'];self.q0=q0=pose(s['q']);self.obj=obj=scene[self.name];self.floor=obj['support_z'];self.held=False
  need(np.max(abs(q0[i]))<.06 and -.02<s['grips'][i]<.82,'unexpected start')
  need(.748<self.floor<.760,'unexpected table height')
  need(mm(obj['center'],[.736,.297] if not i else [.702,-.342])<16,'source mismatch')
  need(all(mm(v['center'],self.goal)>85 for v in scene.values()),'placement zone occupied')
  need(.65<self.goal[0]<.72 and .115<abs(self.goal[1])<.17,'goal outside central region')
  self.board=check_board(scene,goals,arms);need('stages' in self.board and self.board['footprints_ok'],'future board access')
  self.q=q=postpath(i,obj,self.goal,tilt,h);self.h=h
  self.clear,blocked=assess(scene,i,q0,s['grips'],q,self.goal,arms);need(not blocked,str(blocked))
  self.cycle=TowerCycle(ctx,scene);self.cycle.plan.queue=deque([task()[i]])
  l.note('route',side=self.side,goal=self.goal,source=obj,chain=self.clear,board=self.board,q=q.tolist());self.receipts=[]
 def motion(self,targets,speed,phase,ignore=(),guard=None):
  s=self.l.state_payload();i=self.i;st=pose(s['q']);need(max(abs(st[1-i]-self.q0[1-i]))<.02,'inactive arm moved')
  need(.675<s['grips'][i]<.82 if guard is None else guard[0]<=s['grips'][i]<=guard[1],'gripper state')
  path=pair(np.vstack([st[i],targets]),st[1-i],i);need(np.max(np.abs(np.diff(path[:,i],axis=0)))<1.95,'large path step')
  cmd=dict(kind='segment',side=self.side,speed=speed,path=path.tolist(),trim_rounds=0,accuracy_rad=.025,follow_limit_rad=.12,settle_s=.26)
  if guard is not None:cmd['grip']=guard
  return self.send(cmd,s,phase,ignore)
 def gripper(self,target,phase,ignore=()):
  s=self.l.state_payload();return self.send(dict(kind='grip',side=self.side,radians=target),s,phase,ignore)
 def send(self,cmd,s,phase,ignore):
  q=pose(s['q']);i=self.i;g=s['grips'];p=np.array(cmd.get('path',[q,q]));ws=np.tile(g,(len(p),1));ws[-1,i]=cmd.get('radians',g[i]);need(np.isfinite(p).all(),'path values')
  review=checked(self.arms,self.scene,i,p,ws,ignore);self.l.note('review',phase=phase,mesh=review,expected=s)
  self.l.checked_start=s;res=self.l.execute(cmd);self.receipts.append(res)
  print(phase,res.get('outcome'),res.get('residual_rad'),res.get('actual_grips'),flush=True)
  need(res['session']==self.l.session and res.get('outcome') in ('settled','done'),'unsettled '+phase);return res
 def probe(self):
  i=self.i;g=self.start['grips'][i];need(g<.03 or .68<g<.82,'empty gripper not established')
  if g<.03:self.gripper(.79,'open')
  self.motion(self.q[:1],.50,'hover'); self.motion(self.q[1:3],.24,'approach');o=self.l.observe()
  try:
   review=observe_review(o,self.cycle,self.side,self.floor+.038)
   (self.l.root/'grasp.json').write_text(dump(review),encoding='utf8');print('review',review['action'],review['reason'],str(review['measurement'])[:760],flush=True)
  finally:
   self.motion(self.q[1::-1],.22,'exit'); self.motion([self.q0[i]],.50,'return_empty');self.l.observe()
 def close(self):self.cycle.close()

def observed_pair(l):
 good=[]
 for _ in range(5):
  c,_=initial(l)
  if not any(x['kind']=='cap' for x in c['candidates']) and c['state']['grips'][0]>.68:
   # Keep full initial obstacle envelope for the partially occluded thin piece at left.
   cap=load(m/'routes.json')['scene']['cap'].copy();cap.update(method='occlusion_envelope',dims=[.118,.068,.028]);c['candidates'].append(cap)
  if all(sum(x['kind']=='post' and sign*x['center'][1]>0 for x in c['candidates'])==2 for sign in [-1,1]) and all(sum(x['kind']==t for x in c['candidates'])==1 for t in ['cap','long','short']):
   good.append(c)
   if len(good)==2:return good
  time.sleep(.18)
 raise RuntimeError('no two complete real inventories')

if __name__=='__main__':
 arms=arm_models();l=Link(sys.argv[1],sys.argv[2]);route=None
 try:
  l.start();first,ctx=observed_pair(l);route=Route(l,arms,first,ctx,[[.69,.15],[.69,-.15]]);route.probe()
 finally:
  if route:route.close()
  if hasattr(l,'session'):l.finish()
