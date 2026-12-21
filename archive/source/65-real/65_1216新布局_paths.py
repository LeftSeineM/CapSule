from newscene import *
from scipy.interpolate import CubicSpline
from scipy.spatial import cKDTree
from tower_offline import relative_goal,task,support_geometry
from tower_clearance import samples
import math

def split(objs):
 o={a['kind']:a for a in objs if a['kind']!='post'}
 for sign,side in [(1,'left'),(-1,'right')]:
  posts=sorted([a for a in objs if a['kind']=='post' and sign*a['center'][1]>0],key=lambda a:a['center'][0]);assert len(posts)==2
  o[side+'_base'],o[side+'_spare']=posts
 return o

def postpath(side,obj,goal,tilt,h,flip=1):
 axis=np.array(obj['axis'])*np.sign(obj['axis'][0]);yaw=-np.arctan2(*axis[::-1]);floor=obj['support_z']
 return plan_arm(side,np.r_[obj['center'],floor+h],np.r_[goal,floor+h+.0018],axis,tilt,flip,0.,False,yaw)

def pair(q,other,i):
 a=np.stack([q,np.tile(other,(len(q),1))],axis=1);return a if i==0 else a[:,::-1]
def assess(scene,i,q0,grips,qs,goal,arms):
 name=('left_base','right_base')[i]; side=('left','right')[i]
 obj=scene[name]; floor=obj['support_z']; q=pair(np.vstack([q0[i],qs]),q0[1-i],i)
 goalobj=dict(obj,center=list(goal),axis=[1.,0.]); moved=dict(scene,**{name:goalobj})
 # Conservative reserved region around the green piece near the far right of the image.
 boxes=dict(scene);boxes['right_edge']=dict(center=[.664,-.485],axis=[1.,0.],dims=[.19,.105,.1],support_z=floor)
 blocked={}; cl={};
 for k,ix,ws in [('open',[0,0],[grips[i],.79]),('hover',[0,1],[.79]*2),('approach',[1,2,3],[.79]*3),('close',[3,3],[.79,.24]),('lift',[3,4,5],[.28]*3),('carry',list(range(5,14)),[.28]*9),('seat',[13,14,15],[.28]*3),('release',[15,15],[.28,.79]),('withdraw',[15,16,17],[.71]*3)]:
  width=np.tile(grips,(len(ix),1));width[:,i]=ws
  target=k in ('release','withdraw');env=dict(boxes,**{name:goalobj}) if target else boxes
  a=screen(arms,q[ix],width,dict(floor=floor,objects=env),{name} if k in ('close','lift','carry','seat','release') else set())
  if a['conflicts']:blocked[k]=a['conflicts']
  cl[k]=a
 return cl,blocked

def check_board(obs,goals,arms):
 bases={k:dict(obs[k],center=list(g),axis=[1.,0.]) for k,g in zip(('left_base','right_base'),goals)};obs=dict(obs,**bases)
 goal=relative_goal(task()[2],obs);b=obs['long'];tgt=dict(b,**goal)
 diag=dict(goal=goal,footprints_ok=bool(support_geometry(tgt,list(bases.values()),6.)))
 source=np.array(b['axis'])*np.sign(b['axis'][1]);dest=np.array(goal['axis']);turn=np.arctan2(*dest[::-1])-np.arctan2(*source[::-1])
 for h in [.021,.023]:
  for half in [.105,.090,.120]:
   paths=[]
   for i,sign in enumerate([1,-1]):
    for tilt in [24,32,18,40,48]:
     try:qs=plan_arm(i,np.r_[b['center']+source*sign*half,b['support_z']+h],np.r_[goal['center'][:2]+dest*sign*half,goal['support_z']+h+.0018],source,tilt,1,.15,True,turn)
     except ValueError:continue
     paths.append(qs);break
   if len(paths)!=2:continue
   q=np.stack(paths,axis=1);stages={}
   for label,ix,width in [('approach',[0,1,2],[.79]*3),('close',[2,2],[.79,.48]),('lift',[2,3,4],[.48]*3),('transfer',list(range(4,13)),[.48]*9),('seat',[12,13,14],[.48]*3),('release',[14,14],[.48,.79]),('withdraw',[14,15,16],[.79]*3)]:
    stages[label]=screen(arms,q[ix],np.repeat(np.asarray(width)[:,None],2,axis=1),dict(floor=b['support_z'],objects=obs),{'long'})
   if all(not x['conflicts'] for x in stages.values()):return dict(diag,stages=stages,height=h,half=half)
 return diag

if __name__=='__main__':
 f,objects=scan(init,'after_init');scene=split(objects);s=load(init/'result.json')['initialization']['final'];q0=np.array(s['joints']).reshape(2,6);grips=s['grips'];arms=arm_models()
 goals=[[.69,.15],[.69,-.15]]
 board=check_board(scene,goals,arms);print('board',board.get('height'),board.get('half'),board['footprints_ok'],flush=True)
 report=dict(scene=scene,initial=s,version=revision(),goals=goals,board=board,options=[])
 for i,name in enumerate(['left_base','right_base']):
  for tilt in [45,40,35,50,54,30,26]:
   try:q=postpath(i,scene[name],goals[i],tilt,.022)
   except ValueError as e:print(i,tilt,e,flush=True);continue
   cl,bad=assess(scene,i,q0,grips,q,goals[i],arms)
   print(i,tilt,'conflicts',bad,'floor',min(s['min_floor_mm'] for s in cl.values()),'max arm delta',round(float(np.max(abs(q[0]-q0[i]))),3),flush=True)
   report['options'].append(dict(i=i,tilt=tilt,clearance=cl,blocked=bad,q=q.tolist()))
 (m/'routes.json').write_text(json.dumps(report,indent=2,ensure_ascii=False),encoding='utf8')
