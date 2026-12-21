from capture import *
from tower_perception import Wrist
from post_review import gripped_patch_shift

def snapshot(rt,tag):
 o=rt.l.observe();frames=raw(o);s=o['state'];im=cv2.imdecode(np.frombuffer(frames[rt.side],np.uint8),1);j=s['positions'];q=pose(s['q'])[rt.i];tcp,R=fk(rt.i,q)
 c=cue(im);z=rt.floor
 ob=dict(tag=tag,seq=o['seq'],state=s,stamp=o['frames'][rt.side]['stamp_s'],tcp=tcp.tolist(),wrist=c)
 if c['valid']:
  a=c['hits'][0];ob.update(**{k:a[k] for k in ['off','gap','width','top','bottom','span','pixels']})
 ob['grip']=s['grips'][rt.i];ob['jaw_z']=float(tcp[2]-z)
 ob['wood_between']=bool(c['valid'] and abs(ob['off'])<.26*ob['span'] and 73<ob['width']<145 and ob['pixels']>11000 and 110<ob['top']<209 and 274<ob['bottom']<409)
 depth=decode_depth(frames['depth']);geom=depth_geometry(depth);xyz=(geom.origin+geom.rays*depth[:,:,None])/1000
 for key,xy in [('dest',rt.goal),('source',rt.obj['center'])]:
  loc=xyz[(depth>0)&(np.linalg.norm(xyz[:,:,:2]-xy,axis=2)<.031)];h=loc[:,2]-rt.floor
  ob[key+'_points']=dict(table=int((abs(h)<.008).sum()),post=int((abs(h-.038)<.008).sum()),above=int((h>.053).sum()))
 rt.l.note('observation',**ob);print(tag,ob['seq'],'grip',round(ob['grip'],4),'tcp',np.round(tcp,4),'wood',c.get('hits'),'target',ob['dest_points'],flush=True)
 return ob,im

def payload_clear(rt,qs,obj):
 i=rt.i;center=np.array(obj['center']);q=np.asarray(qs);a0,r0=fk(i,q[2]);start=np.r_[center,rt.floor+.019];margin=1
 for u,v in zip(q[2:14],q[3:15]):
  for w in np.linspace(0,1,17):
   a,r=fk(i,u+w*(v-u));ctr=a+r@r0.T@(start-a0)
   need(ctr[2]-.019>=rt.floor-.001,'payload below table')
   for k,other in rt.scene.items():
    if k==rt.name or ctr[2]-.019>other['support_z']+other['dims'][2]+.012:continue
    axis=np.array(other['axis']);rel=ctr[:2]-other['center'];gap=np.linalg.norm(np.maximum(0,abs(np.array([axis,[-axis[1],axis[0]]])@rel)-np.asarray(other['dims'][:2])/2))-.037
    margin=min(margin,gap)
 need(margin>.012,'payload sweep near obstacle');return margin

def update(rt,dx,dy,h=.022):
 a=np.array(rt.obj['axis']);a*=np.sign(a[0]);center=np.array(rt.obj['center'])+a*dx+np.array([-a[1],a[0]])*dy
 src=dict(rt.obj,center=center.tolist());q=postpath(rt.i,src,rt.goal,45,h)
 cl,bad=assess(rt.scene,rt.i,rt.q0,rt.start['grips'],q,rt.goal,rt.arms);need(not bad,'chain '+str(bad));swept=payload_clear(rt,q,rt.obj)
 rt.q=q;rt.l.note('new_route',goal=rt.goal,shift=[dx,dy],h=h,mesh=cl,payload_margin_m=swept,q=q.tolist());rt.dx=dx;rt.dy=dy

def empty_end(rt):
 rt.motion(rt.q[1::-1],.24,'empty_exit');rt.motion([rt.q0[rt.i]],.5,'empty_park');rt.l.observe()

def qualified(a):
 return bool(a['wood_between'] and a['gap']>=5 and .68<a['grip']<.82 and .012<a['jaw_z']<.039 and a['span']>190 and a['top']<195 and a['bottom']>=299)

def approach(rt):
 i=rt.i
 update(rt,.014 if i==0 else .010,-.009 if i==0 else -.004)
 if rt.start['grips'][i]<.03:rt.gripper(.79,'open')
 rt.motion(rt.q[0:1],.5,'hover');rt.motion(rt.q[1:3],.24,'approach')
 for j in range(3):
  a,im=snapshot(rt,'align'+str(j));b,_=snapshot(rt,'align_check'+str(j))
  if qualified(a) and qualified(b) and abs(a['off']-b['off'])<6 and abs(a['bottom']-b['bottom'])<10:return b
  if j==2 or not a['wrist']['valid'] or not b['wrist']['valid']:break
  if abs(b['off'])>58 or b['gap']<0:break
  dx=rt.dx+(.005 if b['bottom']<299 else 0);dy=rt.dy-float(np.clip(b['off']*.00025,-.004,.004))
  if dx>.021 or abs(dy)>.014 or max(abs(dx-rt.dx),abs(dy-rt.dy))<.001:break
  update(rt,dx,dy);rt.motion(rt.q[2:3],.08,'adjust')
 empty_end(rt);raise RuntimeError('no confirmed engagement')

def holdpair(a,b):
 return a['wood_between'] and b['wood_between'] and .255<a['grip']<.43 and .255<b['grip']<.43 and abs(a['grip']-b['grip'])<.018 and a['span']<148 and b['span']<148 and abs(a['off'])<22 and abs(b['off'])<22

def trial(rt):
 i=rt.i;name=rt.name;before=approach(rt)
 rt.gripper(.24,'close',[name]);a,im=snapshot(rt,'closed');b,im2=snapshot(rt,'closed_check')
 if not holdpair(a,b):
  if a['grip']<=.25 and b['grip']<=.25 and b['source_points']['post']>45:
   rt.gripper(.79,'open_missed',[name]);snapshot(rt,'missed_on_table')
  raise RuntimeError('review closed feedback before lift')
 guard=[max(.25,b['grip']-.026),min(.45,b['grip']+.03)];q=pose(b['state']['q'])[i];tcp,R=fk(i,q);target=solve(i,tcp+[0,0,.028],R,q)
 rt.motion([target],.16,'short_lift',[name],guard);c,im3=snapshot(rt,'short_lifted');d1,im4=snapshot(rt,'confirm_lift')
 dz=d1['tcp'][2]-b['tcp'][2];shift=gripped_patch_shift(im2,im4);rt.l.note('lift_evidence',dz=dz,shift=shift);print('lift delta',dz,'shift',shift,flush=True)
 need(holdpair(c,d1) and .012<dz<.045 and abs(d1['grip']-b['grip'])<.023 and abs(d1['top']-b['top'])<18 and abs(d1['off']-b['off'])<14,'lift review')
 return b,d1,guard

if __name__=='__main__':
 class Offline:
  arm='left'
  def note(self,*args,**kw):pass
 log=[json.loads(row)['ctx'] for row in (m/'post-runs/l-probe02/client.jsonl').read_bytes().splitlines() if json.loads(row)['kind']=='scene'];arm=arm_models()
 for side in ['left','right']:
  l=Offline();l.arm=side;r=Route(l,arm,log[0],log[1],[[.69,.15],[.69,-.15]])
  update(r,.014 if side=='left' else .01,-.009 if side=='left' else -.004);print(side,r.q[2]);r.close()
