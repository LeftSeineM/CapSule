from openpath85 import *
import wrist_adapter85 as wa
source='check-20261219-045217-'
j=json.loads(next(l[6:] for l in open(source+'sdk.txt') if l.startswith('AFTER ')))['joints']
coef=np.array(json.load(open('quality.json'))['table_z_xy1_m'])
def assess(j,im):
 q.update(j);s=np.array([q[n] for n in names]);p,b=tcp(s)
 h=p[2]-np.r_[p[:2],1]@coef
 a=wa.evaluate(im,j['left_arm_gripper'],h)
 low=[];green=np.asarray(trimesh.load('obj06.ply').vertices);near=[]
 for width in np.linspace(j['left_arm_gripper'],.24,31):
  grip(width)
  for k in ('left_arm_gripper_left_link','left_arm_gripper_right_link'):
   t=fk(k);pts=mesh[k]@t[:3,:3].T+t[:3,3]
   low.append(np.min(pts[:,2]-np.c_[pts[:,:2],np.ones(len(pts))]@coef))
   box=bounds(k);near.append(np.min(np.linalg.norm(np.maximum(0,np.maximum(box[0]-green,green-box[1])),axis=1)))
 return dict(estimated_min_z_vs_table_mm=min(low)*1000,green_bbox_vs_observed_mm=min(near)*1000,legacy=a,initial_tcp=p.tolist())
if __name__=='__main__':
 a=assess(j,cv.imread(source+'left.jpg'));print(a)
 Path('close_review85.json').write_text(json.dumps(a,default=float))
