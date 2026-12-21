"""Offline only. Verify measured motion separately from RPC and mode acknowledgements."""
from pathlib import Path
import math
import json
from collections import Counter
from guarded_tower_executor import latest_transition, verify_joint_transition, RecoveryBlocked

BASE=Path(__file__).resolve().parent

def vector(values):
    if len(values)!=2 or any(len(arm)!=6 for arm in values):
        raise ValueError('incomplete joint vector')
    q=[float(v) for arm in values for v in arm]
    if not all(math.isfinite(v) for v in q):raise ValueError('invalid feedback')
    return q

def score(first, goal, out, back, *, tolerance=.017):
    a,b,c,d=map(vector,(first,goal,out,back))
    changes=[i for i in range(12) if abs(b[i]-a[i])>1e-6]
    if len(changes)!=1:raise ValueError('requires exactly one commanded axis')
    i=changes[0]
    if not math.isfinite(tolerance) or not 0<tolerance<abs(b[i]-a[i])/2:
        raise ValueError('step too small for tolerance')
    peak=max(abs(x-y) for x,y in zip(b,c))
    residual=max(abs(x-y) for x,y in zip(a,d))
    return dict(axis=('left' if i<6 else 'right')+str(i%6+1),
        target_delta_rad=b[i]-a[i], measured_delta_rad=c[i]-a[i],
        commanded_axis_return_error_rad=abs(a[i]-d[i]),
        max_outbound_error_rad=peak, max_return_error_rad=residual,
        max_idle_axis_delta_rad=max(abs(q[j]-a[j]) for q in (c,d) for j in range(12) if j!=i),
        endpoints_consistent=max(peak,residual)<=tolerance)

def inspect():
    history=json.loads((BASE/'65_previous_empty_probe.json').read_bytes())
    previous=score(history['start'],history['target'],history['outbound']['q'],history['returned']['q'])
    stuck=score(history['start'],history['target'],history['start'],history['start'])
    assert previous['endpoints_consistent'] and not stuck['endpoints_consistent']
    lines=(BASE/'65_takeover_transitions.txt').read_text(encoding='utf8').splitlines()
    target,ts,mode=latest_transition(lines)
    try:
        verify_joint_transition(lines,ts)
    except RecoveryBlocked as ex:
        rejection=str(ex)
    else:
        rejection=None
    health=[json.loads(l) for l in (BASE/'65_takeover_health.jsonl').read_bytes().splitlines()]
    motors=set()
    groups=Counter()
    alarms=Counter()
    error_codes=Counter()
    states=Counter()
    for row in health:
        if row.get('event')!='sample':continue
        message=row['message']
        if row['topic']=='/robot_state':states[message['robot_state']]+=1
        if row['topic']=='/application/error_codes':
            for e in message['error_codes']: alarms[e['error_code']]+=1
        if row['topic']=='/diagnostics':
            for st in message['status']:
                if not st['name'].endswith('Motor Status'):continue
                groups[st['name']]+=1
                for kv in st['values']:
                    if kv['key'].endswith('_error_code'):
                        motors.add(kv['key'])
                        error_codes[kv['value']]+=1
    return dict(previous_endpoint_check=previous,simulated_no_motion=stuck,
        current_passive_sample=dict(at=health[-1]['received_utc'],controller_target=target,
        last_activated=sorted(mode.active),last_deactivated=sorted(mode.inactive),
        controller_rejection=rejection,arm_states=states,system_alarms=alarms,
        motor_groups=groups,unique_motors=len(motors),motor_code_samples=error_codes),
        live_following_result=None)

if __name__=='__main__':
    result=inspect()
    print(json.dumps(result,indent=2))
    (BASE/'65_empty_readiness.json').write_text(json.dumps(result,indent=2)+'\n',encoding='utf8')
