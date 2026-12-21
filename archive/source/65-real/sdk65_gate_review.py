"""Offline audit only. No SDK imports, hardware requests, approval or executable trajectories."""
from pathlib import Path
from math import isfinite
import json,hashlib

BASE=Path(__file__).resolve().parent
# Constants of the archived r01 client and server. Fail on a version mismatch.
MARGIN=.030
START_WINDOW=.004
LIFT_HOME=.060
ORDER=tuple(f'{s}_arm_joint{i}' for s in ('left','right') for i in range(1,7))+(
    'left_arm_gripper','right_arm_gripper','lift_joint','head_pitch_joint','head_yaw_joint')
def doc(name):return json.loads((BASE/name).read_bytes())
def records(name):
    return [json.loads(r) for r in (BASE/name).read_bytes().splitlines() if r.lstrip().startswith(b'{')]

def joint_source(names,values):
    """Check a single complete message, never fill holes from another exposure."""
    if len(set(names))!=len(names) or len(names)!=len(values):raise ValueError('joint names')
    inputs=dict(zip(names,values))
    if any(type(x) not in (int,float) or not isfinite(x) for x in values):raise ValueError('bad value')
    missing=[k for k in ORDER if k not in inputs]
    return dict(count=len(names),missing=missing,available=not missing,
                ordered_positions=None if missing else [inputs[k] for k in ORDER])

def margin_conflicts(q,limits):
    if len(q)!=6 or not all(isfinite(x) for x in q):raise ValueError('bad pose')
    out=[]
    for i,(v,lo,hi) in enumerate(zip(q,*limits,strict=True),1):
        # Both bounds are strict; touching endpoints is still an empty intersection.
        a=max(lo+MARGIN,v-START_WINDOW)
        b=min(hi-MARGIN,v+START_WINDOW)
        if a>=b:
            out.append(dict(axis=i,measured_rad=v,distance_to_limit_rad=min(v-lo,hi-v),
                            interval_gap_rad=a-b,outside_physical_range=not lo<=v<=hi))
    return out

def review():
    manifest=doc("65_control_live_stage_manifest.json")["files"]
    manifest.update(doc("65_control_live_client_manifest.json")["files"])
    for name in ('sdk65_motion.py','sdk65_control.py','sdk65_sol_client.py','calibration.json','sdk65_runtime.py'):
        if hashlib.sha256((BASE/name).read_bytes()).hexdigest()!=manifest[name]:
            raise ValueError("r01 version mismatch: "+name)
    log={x['event']:x for x in records("65_operations.jsonl")}
    current=records('65_lift050_final_live_preflight.txt')[0]['pose_after']['positions']
    snapshot=next(x['result']['data'] for x in records('65_control_live_smoke.jsonl')
                  if x.get('name')=='state.get_all_joint_states')
    preflight=doc('65_lift050_final_preflight_summary.json')
    limits=doc('calibration.json')['limits']
    historical=doc('65_previous_empty_probe.json')
    samples={k:[s['q'] for s in log[k]['data']] for k in
             ('stationary_prehome','post_home','post_joint_mode')}
    samples['old_empty_start']=historical['start']
    samples['old_empty_goal']=historical['target']
    samples['last_observation']=[[current[f'{s}_arm_joint{i}'] for i in range(1,7)]
                                  for s in ('left','right')]
    matrix={}
    for name,poses in samples.items():
        matrix[name]=dict(max_arm_abs_rad=max(abs(x) for side in poses for x in side),
            incompatible_if_commanded={s:margin_conflicts(q,limits) for s,q in zip(('left','right'),poses,strict=True)})
    delta=max((abs(u-v),s,i) for s,a,b in zip(('left','right'),samples['post_home'],samples['post_joint_mode'])
              for i,(u,v) in enumerate(zip(a,b),1))
    controls=doc('65_rpc_audit.json')
    status=records('65_vendor_home_review_scene_passive.jsonl')[-1]['samples']['/monitored_planning_scene']
    return dict(scope='r01 archive only; no motion authority',last_submission=preflight['fresh_control_plan_submitted'],
        last_precheck_passed=preflight['preflight_passed'],
        visible_scene_updates=status,geometry_limits=dict(trajectory_margin=MARGIN,start_window=START_WINDOW,
              direct_lift_home_gate=LIFT_HOME,intersection_analysis='first sample of commanded arm only'),
        first_sample_intersections=matrix,
        old_empty_passed_under_original_executor=historical["passed"],
        original_lift_settled_m=log['height_final']['data'],
        separated_samples_not_switch_jump=dict(max_abs_delta_rad=delta[0],side=delta[1],axis=delta[2],
                 elapsed_s=log['post_joint_mode']['timestamp']-log['post_home']['timestamp']),
        observation_contract=dict(observe=joint_source(list(current),list(current.values())),
                         full_state_read=joint_source(snapshot['name'],snapshot['position'])),
        control_mode_calls={k:controls[k]['mode_calls_before_first_command'] for k in ('control','failure')},
        hardware_acceptance=None)

if __name__=='__main__':
    report=review()
    (BASE/'65_gate_review.json').write_text(json.dumps(report,indent=2)+'\n',encoding='utf8')
    print('submitted',report['last_submission'])
    for tag,case in report['first_sample_intersections'].items():
        print(tag,round(case['max_arm_abs_rad'],6),
              {s:[(r['axis'],round(r['interval_gap_rad'],6)) for r in items]
               for s,items in case['incompatible_if_commanded'].items()})
    print(report['observation_contract'])
