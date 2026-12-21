from pathlib import Path
import json,csv,os
base=Path(__file__).resolve().parent
J=base.parent.parent/'.tmp/sdk-tower/sol65-restart-1212-j2'
src=J/'stage.jsonl'
events=[json.loads(row) for row in src.read_bytes().splitlines() if row.strip()]
assert all(a['ts']<=b['ts'] for a,b in zip(events,events[1:]))
initial=events[0]['ts']
pause=next(row for row in events if row['event']=='timed_run_paused')
start=next((row['ts'] for row in events if row['ts']>pause['ts'] and row['event']!='timed_pause'),None)
with (base/'65_sol_timing.csv').open('w',encoding='utf-8-sig',newline='') as f:
 w=csv.writer(f)
 w.writerow(['原始时间戳','自首次取图起秒数','从恢复取样起秒数','距上一记录秒数','记录事件','Sol技能','臂','夹爪回读rad','关节最大残差rad'])
 prev=initial
 for row in events:
  ts=row['ts']
  w.writerow([ts,round(ts-initial,3),round(ts-start,3) if start and ts>=start else '',round(ts-prev,3),row['event'],row.get('action',''),row.get('arm',''),row.get('g',''),row.get('residual','')])
  prev=ts
(base/'65_sol_events.jsonl').write_bytes(src.read_bytes())
print('total',len(events),'elapsed',round(prev-initial,3),'resume',start)
print([(r['event'],round(r['ts']-initial,2)) for r in events[-5:]])
