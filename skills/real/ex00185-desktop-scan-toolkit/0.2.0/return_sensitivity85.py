from clearance85 import *
pre='check-20261219-041038-'
j=json.loads(next(l[6:] for l in open(pre+'sdk.txt') if l.startswith('AFTER ')))['joints']
q.update(j)
s=np.array([j[k] for k in names])
old=np.array(json.load(open('reset_replan85.json'))['nodes'])
nodes=np.vstack([s,old[2:]])
previous=[]
for run in ('run85-20261219-040005','run85-20261219-040936'):
 e=[json.loads(l) for l in open(run+'-events.jsonl')]
 for b,z in zip([i for i in e if i['event']=='begin'],[i for i in e if i['event']=='end']):
  v=np.array([z['state']['joints'][n] for n in names]);t=np.array(b['target']);a=np.array(b['start'])
  previous.append(dict(source=run,goal=t.tolist(),readback=v.tolist(),requested4=t[3]-a[3],actual4=v[3]-a[3],error4=v[3]-t[3],seconds=z['wall']-b['wall']))
t0=time.perf_counter()
res=dict(status='offline sensitivity only, no motion',measured=previous,start=s.tolist(),start_tip=tcp(s)[0].tolist(),scenarios=[])
for bias in [0,s[3]-previous[-1]['goal'][3]]:
 path=nodes.copy();path[1:,3]+=bias
 rows=np.vstack([np.linspace(a,b,10) for a,b in zip(path,path[1:])])
 r=validate(rows);r.update(bias4=bias,nodes=path.tolist(),max_joint_segment=float(np.max(abs(np.diff(path,axis=0)))))
 res['scenarios'].append(r)
res['planning_s']=time.perf_counter()-t0
Path('return_sensitivity85.json').write_text(json.dumps(res,indent=2))
print(res['planning_s'],res['start_tip'],[(min(i['distance'].values()),i['distance']['above scene'],i['max_joint_segment']) for i in res['scenarios']])
