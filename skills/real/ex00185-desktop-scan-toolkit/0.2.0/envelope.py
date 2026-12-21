from pathlib import Path
exec(Path(__file__).with_name('fit85.py').read_text().split('z=np.asarray')[0].replace('033013','033455'))
mesh={}
for side in ['left','right']:
 for link in ['link'+str(i) for i in range(1,7)]+['gripper_'+s+'_link' for s in ['base','left','right','camera_base']]:
  k=side+'_arm_'+link
  el=urdf.find('link[@name="'+k+'"]/visual/geometry/mesh')
  mesh[k]=trimesh.load(Path(el.get('filename')).name).convex_hull.vertices
def bounds(k):
 t=fk(k);p=mesh[k]@t[:3,:3].T+t[:3,3];return np.array([p.min(0),p.max(0)])
if __name__=='__main__':
 q0=q.copy();allb=[]
 for w in np.linspace(1,0,21):
  for k in q:
   if '_arm_joint' in k:q[k]=q0[k]*w
  allb.append({k:bounds(k).tolist() for k in mesh})
 for k in mesh:
  x=np.array([i[k] for i in allb]);print(k,x[:,0].min(0).round(3),x[:,1].max(0).round(3))
 Path('home_envelope.json').write_text(json.dumps(dict(initial=q0,interpolated=allb)))
