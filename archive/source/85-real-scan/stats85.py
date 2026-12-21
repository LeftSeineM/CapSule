from pathlib import Path
import json,numpy as np,collections
p='run85-20261219-034502-'
def rows(n):return [json.loads(l) for l in Path(p+n).read_text().splitlines()]
stats={}
for n in ['head','left','right']:
 a=np.array(rows(n+'.jsonl'));g=np.diff(a[:,0]);stats[n]=dict(count=len(a),start=a[0,0],end=a[-1,0],span_s=np.ptp(a[:,0]),max_gap_ms=max(g)*1000,fps=len(g)/np.ptp(a[:,0]),bytes=int(sum(a[:,2])))
 assert np.all(g>0) and np.all(np.diff(a[:,1])==a[:-1,2])
e=rows('events.jsonl');b=[i for i in e if i['event']=='begin'];ends=[i for i in e if i['event']=='end'];states=collections.Counter()
for l in Path(p+'ros.jsonl').open():
 try:x=json.loads(l)
 except:continue
 if x.get('topic')=='/robot_state' and 'message'in x:states[x['message']['robot_state']]+=1
stats.update(states=dict(states),motions=len(b),arm_seconds=sum(y['wall']-x['wall'] for x,y in zip(b,ends)),max_endpoint=max(y['error'] for y in ends),max_follow=max(i['error'] for i in e if i['event']=='feedback'),endstate=e[-1])
print(stats);Path(p+'stats.json').write_text(json.dumps(stats,indent=2))
