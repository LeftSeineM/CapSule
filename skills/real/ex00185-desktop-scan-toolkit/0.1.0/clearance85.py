from hover85 import *
import time
sys.path.insert(0,'../../.tmp/fcl85')
import fcl
def make(k):
 tag=urdf.find('link[@name="'+k+'"]/visual/geometry/mesh')
 m=trimesh.load(k+'.STL' if k in body else Path(tag.get('filename')).name)
 b=fcl.BVHModel();b.beginModel(len(m.faces),len(m.vertices));b.addSubModel(np.asarray(m.vertices),np.asarray(m.faces,dtype=np.int32));b.endModel()
 return fcl.CollisionObject(b)
body=['lift_link','head_yaw_link','head_pitch_link']
left=[k for k in mesh if k.startswith('left')]
objects={k:make(k) for k in left+body}
for k in body:mesh[k]=trimesh.load(k+'.STL').convex_hull.vertices
def validate(rows):
 low={};tip=[];high=0
 for row in rows:
  assert np.all(row>=lo) and np.all(row<=hi)
  tip.append(tcp(row)[0].tolist())
  for k,o in objects.items():
   t=fk(k);o.setTransform(fcl.Transform(t[:3,:3],t[:3,3]))
  for i,k in enumerate(left):
   box=bounds(k);high=max(high,box[1,2])
   for name,val in [('side',box[0,1]),('above scene',box[0,2]-.8)]:
    low[name]=min(low.get(name,2),float(val))
   for l in body+left[:max(0,i-1)]:
    if (i==0 and l=='lift_link') or (i>=6 and l in left[5:]):continue
    dist=fcl.distance(objects[k],objects[l],fcl.DistanceRequest(),fcl.DistanceResult())
    pair=k+'/'+l;low[pair]=min(low.get(pair,2),dist)
 print(sorted(low.items(),key=lambda x:x[1])[:10],high,low['side'],low['above scene'])
 return dict(distance=low,highest=high,tips=tip)
if __name__=='__main__':
 start=time.perf_counter()
 target=np.array([.187,2.135,-1.947,.953,-.078,.169])
 path=np.linspace(q0,target,101)
 res=validate(path);res['planning_s']=time.perf_counter()-start
 Path('path_check.json').write_text(json.dumps(res,indent=2))
