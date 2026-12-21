from close_review85 import *
r='run85-20261219-045357-'
e=[json.loads(l) for l in open(r+'events.jsonl')]
b=next(x for x in e if x['event']=='begin')
s=np.array(b['start']);t=np.array(b['target']);p=tcp(s)[0];z=tcp(t)[0]
rows=[]
for x in e:
 if x['event'] not in ['end','sample','after']:continue
 v=x.get('state',x.get('readback'))['joints'];a=np.array([v[k] for k in names])
 row=dict(name=x['event'],seq=x.get('seq'),delta_mm=(tcp(a)[0]-p)*1000,joint_error=a-t)
 rows.append(row);print(row['name'],row['seq'],row['delta_mm'].round(3))
 if x['event']=='end':
  ee=tcp(a)[0];effect=[]
  for i in range(6):
   c=a.copy();c[i]=t[i];effect.append((ee-tcp(c)[0])*1000)
  print('one at time effect',np.round(effect,2))
Path(r+'delta.json').write_text(json.dumps(dict(planned=(z-p)*1000,actual=rows,single_joint_sensitivity_mm=effect),default=lambda x:x.tolist(),indent=2))
