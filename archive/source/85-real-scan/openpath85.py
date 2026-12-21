from clearance85 import *
source='check-20261219-041938-'
initial=json.loads(next(l[6:] for l in open(source+'sdk.txt') if l.startswith('AFTER ')))['joints']
def grip(v):
 q['left_arm_gripper']=v
 for side in ['left','right']:
  node=joints['left_arm_gripper_'+side+'_link'];m=node.find('mimic')
  angle=float(m.get('multiplier'))*v+float(m.get('offset'))
  assert float(node.find('limit').get('lower'))<=angle<=float(node.find('limit').get('upper'))
  q[node.get('name')]=angle
def opening(j):
 q.update(j);dist=[]
 for v in np.linspace(j['left_arm_gripper'],.79,31):
  grip(v)
  fingers=['left_arm_gripper_'+k+'_link' for k in ['left','right']]
  boxes=[bounds(k) for k in fingers]
  dist.append([v,min(b[0,2] for b in boxes)-.8,min(b[0,1] for b in boxes)-max(bounds(k)[1,1] for k in mesh if k.startswith('right')),np.linalg.norm(fk(fingers[0].replace('_link','_tip_link'))[:3,3]-fk(fingers[1].replace('_link','_tip_link'))[:3,3])])
 print('open',np.min(dist,axis=0),dist[-1]);return dist
if __name__=='__main__':
 t=time.perf_counter()
 dist=opening(initial)
 start=np.array([q[n] for n in names])
 target=np.array([.187,2.135,-1.947,.953,-.078,.169])
 a=validate(np.linspace(start,target,101))
 a.update(grips=dist,initial=initial,target=target.tolist(),planning_s=time.perf_counter()-t)
 Path('reopen_geometry.json').write_text(json.dumps(a,indent=2))
 print(min(a['distance'].values()),a['planning_s'])
