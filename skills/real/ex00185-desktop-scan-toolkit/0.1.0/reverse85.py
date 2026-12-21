from clearance85 import *
initial=json.loads(next(l[6:] for l in open('check-20261219-035856-sdk.txt') if l.startswith('AFTER ')))['joints']
q.update(initial)
s=np.array([q[n] for n in names])
prev=json.load(open('run85-20261219-034502-timeline.json'))
assert np.max(abs(s-prev[15]['q_left']))<.005
nodes=np.array([s]+[prev[i]['q_left'] for i in range(12,2,-1)])
assert abs(np.diff(nodes,axis=0)).max()<.24
t=time.perf_counter()
a=validate(np.vstack([np.linspace(u,v,11) for u,v in zip(nodes,nodes[1:])]))
a.update(nodes=nodes.tolist(),seconds=time.perf_counter()-t)
assert min(a['distance'].values())>0
Path('reverse85.json').write_text(json.dumps(a,indent=2))
print(a['seconds'],nodes[1])
