from transfer import *
from types import SimpleNamespace

def saved(r):return [json.loads(x) for x in (r/'client.jsonl').read_bytes().splitlines()]
def recover(run,side):
 root=m/'post-runs'/run;record=saved(root);last=lambda k:[x for x in record if x['kind']==k][-1]
 before=next(x for x in record if x.get('tag')=='closed_check');seat=next(x for x in record if x.get('tag')=='seat_check');goal=last('checked_carry')['goal'];orig=last('route');obs=last('scene')['ctx'];n=last('new_route');scene=split(obs['candidates']);scene.setdefault('cap',dict(load(m/'routes.json')['scene']['cap'],dims=[.118,.068,.028]));name=side+'_base';i=int(side=='right');u=np.array(orig['source']['axis']);u*=np.sign(u[0]);dx,dy=n['shift'];src=dict(orig['source'],center=(np.asarray(orig['source']['center'])+dx*u+dy*np.array([-u[1],u[0]])).tolist());qs=postpath(i,src,goal,45,n['h']);rt=Route.__new__(Route);rt.arms=arm_models();rt.side=side;rt.i=i;rt.name=name;rt.scene=scene;rt.obj=orig['source'];rt.floor=rt.obj['support_z'];rt.goal=orig['goal'];rt.q0=pose(obs['state']['q']);rt.q=qs;rt.dest=goal;rt.sit=seat;rt.before=before;rt.support=last('support_before')['area'];rt.receipts=[];rt.ctx=obs
 need(last('verified')['count']>0 and last('halt')['reason']=='table not confirmed' and run=='right-adapt09' and side=='right','unexpected prior boundary');need(last('start')['revision']==revision(),'version change');return rt

def check_seated(rt,a,b):
 ref=rt.before;last=rt.sit;i=rt.i
 need(holdpair(a,b) and rt.support['table']>110 and rt.support['top']<20,'support or grip unknown')
 for ob in (a,b):
  need(abs(ob['grip']-last['grip'])<.008 and max(abs(np.subtract(ob['state']['q'],last['state']['q'])))<.008,'grip or pose changed')
  need(abs(ob['jaw_z']-ref['jaw_z'])<.003 and abs(ob['top']-ref['top'])<6 and abs(ob['off']-ref['off'])<5,'height relative to first table grasp not confirmed')
  rawdepth=(rt.l.root/('s%03d_depth.bin'%ob['seq'])).read_bytes()
  dep=decode_depth(rawdepth);g=depth_geometry(dep);xyz=(g.origin+g.rays*dep[:,:,None])/1000
  ring=np.linalg.norm(xyz[:,:,:2]-rt.goal,axis=2);z=xyz[:,:,2]
  points=z[(ring>.031)&(ring<.060)&(abs(z-rt.floor)<.008)&(dep>0)]
  need(len(points)>180 and abs(np.median(points)-rt.floor)<.003 and ob['dest_points']['table']>0 and mm(ob['tcp'][:2],rt.dest)<13,'table plane not confirmed')
  rt.l.note('support_ring',samples=len(points),median=float(np.median(points)),reference=rt.floor,inner=ob['dest_points'])
 p=pose(b['state']['q']);gr=b['state']['grips'];width=np.array([gr,gr],float);width[1,i]=.79
 rt.scene[rt.name]=dict(rt.obj,center=rt.goal,axis=[1.,0.]);check=checked(rt.arms,rt.scene,i,[p,p],width,[rt.name]);exitq=pair(np.vstack([p[i],rt.q[15:],rt.q0[i]]),p[1-i],i);widths=np.tile(width[1],(len(exitq),1));widths[:,i]=.685
 wd=checked(rt.arms,rt.scene,i,exitq,widths)
 return dict(support_reference=rt.support,table_height_delta_mm=1000*(b['jaw_z']-ref['jaw_z']),top_delta_px=b['top']-ref['top'],release=check,withdraw=wd)

def release(rt):
 a,_=snapshot(rt,'at_rest');b,_=snapshot(rt,'at_rest2');report=check_seated(rt,a,b);rt.l.note('support_review',**report);print(report,flush=True)
 rt.gripper(.40,'unload',[rt.name]);t,_=snapshot(rt,'unloaded');v,_=snapshot(rt,'unloaded_check')
 for x in [t,v]:need(.33<x['grip']<.50 and x['wrist']['valid'] and abs(x['top']-b['top'])<12 and abs(x['jaw_z']-b['jaw_z'])<.004,'partial unload review')
 need(abs(v['top']-t['top'])<5 and abs(v['off']-t['off'])<6,'unload unstable')
 rt.gripper(.79,'release',[rt.name]);p,_=snapshot(rt,'open_check');need(p['grip']>.675,'not open')
 rt.motion(rt.q[15:],.28,'withdraw');rt.l.observe();rt.motion([rt.q0[rt.i]],.48,'park');return verify(rt)
if __name__=='__main__':
 rt=recover(sys.argv[1],sys.argv[3]);rt.l=SimpleNamespace(root=m/'post-runs'/sys.argv[1],note=lambda *a,**k:None);print(check_seated(rt,rt.sit,rt.sit));
 if sys.argv[2]=='offline':sys.exit()
 l=Link(sys.argv[2],rt.side);rt.l=l
 try:l.start();release(rt)
 finally:
  if hasattr(l,'session'):l.finish()
