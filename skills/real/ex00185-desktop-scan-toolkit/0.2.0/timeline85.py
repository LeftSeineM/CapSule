from hover85 import *
run='run85-20261219-034502-'
e=[json.loads(l) for l in Path(run+'events.jsonl').read_text().splitlines()]
stats=json.load(open(run+'stats.json'));start=stats['head']['start']
prev=None;records=[]
for k in e:
 if k['event']=='begin':begin=k['wall'];tgt=k['target']
 if k['event']=='end':end=k['wall'];err=k['error']
 if k['event']!='sample':continue
 i=k['seq'];j=k['state']['joints'];q.update(j)
 a=np.array([j[n] for n in names]);v=tcp(a)[0]
 row=dict(seq=i,second=k['wall']-start,xyz_mm=(1000*v).tolist(),q_left=a.tolist(),grips=[j['left_arm_gripper'],j['right_arm_gripper']],lift=j['lift_joint'])
 if 3<=i<=13:row.update(begin_s=begin-start,end_s=end-start,target=tgt,settle_included_s=end-begin,endpoint_error_rad=err,delta_mm=(1000*(v-prev)).tolist())
 records.append(row);prev=v
 print(i,round(row['second'],2),np.round(row['xyz_mm'],1))
print('test',np.subtract(records[3]['q_left'],records[2]['q_left']),'elapsed',records[3]['begin_s'],records[13]['end_s'])
Path(run+'timeline.json').write_text(json.dumps(records,indent=2))
