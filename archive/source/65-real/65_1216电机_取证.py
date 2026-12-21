"""Analyze recorded readbacks only, never clear protection or request motion."""
import sys,json,hashlib,shutil,datetime
from collections import Counter
from pathlib import Path
here=Path(__file__).resolve().parent
fix=here.parent/'guardian65-livecheck'/'motor_fix'
sys.path.insert(0,str(fix))
from motor_status_compat import diagnose_local_evidence
from restart_acceptance import evaluate_restart
def read(p):return json.loads(p.read_bytes())
def save(p,doc):p.write_text(json.dumps(doc,indent=2,ensure_ascii=False,allow_nan=False),encoding='utf8')
def sha(p):return hashlib.sha256(p.read_bytes()).hexdigest()
before,ret,after=[json.loads(x) for x in (here/'restart.jsonl').read_bytes().splitlines()]
assert ret['rc']==0 and before['no_clients'] and after['no_clients'] and before['owner_lock']
def inspect(snap,clip):
    key=clip['sid']
    scene=here/('scene-'+key)
    take=here/('take-'+key)
    status=read(scene/'status.json')
    assert status['serial']==before['serial'] and status['session']==key
    diag=status['recording']['diagnostics']
    passive=take/'passive.jsonl'
    rows=[json.loads(x) for x in passive.read_bytes().splitlines()]
    results=diagnose_local_evidence(scene/'status.json',passive)
    save(here/('diagnosis-'+key+'.json'),results)
    states=Counter((r["message"]["robot_state"],r["message"]["error_msg"]) for r in rows if r['event']=='sample' and r['topic']=='/robot_state')
    codes=Counter((e['error_code'],e['exception']) for r in rows if r['event']=='sample' and r['topic']=='/application/error_codes' for e in r['message']['error_codes'])
    temps=[];errors=[];motor_groups=Counter()
    for r in rows:
        if r['event']!='sample' or r['topic']!='/diagnostics':continue
        for s in r['message']['status']:
            if not s['name'].endswith(': Motor Status'):continue
            motor_groups[s['name']]+=1
            for v in s['values']:
                if v['key'].endswith('_temp'):temps.append(float(v['value']))
                if v['key'].endswith('_error_code'):errors.append(int(v['value']))
    obs=read(scene/'second'/'observation.json')
    assert not obs['errors'] and obs['session']==key
    q=obs['state']['q']
    sdk=dict(serial=status['serial'],left_arm=dict(ok=not obs['errors'],position=q[:6]),right_arm=dict(ok=not obs['errors'],position=q[6:]))
    services={}
    for name,record in snap['instances'].items():
        uid,state,ts,pid,service=record.split()
        services[name]=dict(id=uid,running=state=='running',started_at=ts,pid=int(pid))
    snapdata=dict(services=services,window={k:status[k] for k in ['ok','busy','closed']},sdk=sdk,protection=results['passive'])
    result=dict(session=key,version=diag["sdk_version"],sdk_motor_timeout=results["sdk_arm_rpc_deadline"],elapsed_ms={k:round((v[1]-v[0])*1000,2) for k,v in diag['rpc_times'].items()},mode=diag.get('mode',diag.get('mode_error')),no_publisher=results['arm_status_topics_without_publisher'],state_counts=[[*k,n] for k,n in states.items()],faults=[[*k,n] for k,n in codes.items()],temp_c=[min(temps),max(temps)],motor_error_code_counts=Counter(errors),motor_samples=motor_groups,common_wall_interval=clip['overlap'],video=clip['file'],camera_stats=clip['cameras'],raw_capture=clip['raw_report'])
    print(key,result['state_counts'],result['faults'],result['temp_c'],result['motor_error_code_counts'],result['sdk_motor_timeout'],result['no_publisher'])
    return result,snapdata
v1,v2=map(read,[here/'clip.json',here/'postclip.json'])
a,u=inspect(before,v1)
b,v=inspect(after,v2)
test=evaluate_restart(u,v)
print(test['checks'],test['execution_gate'])
assert test['execution_gate']=='blocked' and test['checks']['only_sdk_service_changed']
save(here/'restart_review.json',test)
save(here/'final.json',dict(serial=before['serial'],sdk_restart_count=1,service_restart_return_code=ret['rc'],observed_restart_seconds=round(after['utc_s']-before['utc_s'],3),service_check=test['checks'],window_note="采集器只读，记录了锁、无连接、busy、closed 和进程退出。未提供其他窗口字段，保留为空，不填运动许可。",before=a,after=b,unrecorded_between_clips_s=round(v2['overlap'][0]-v1['overlap'][1],3),first_to_last_camera_s=round(v2['overlap'][1]-v1['overlap'][0],3),motion_submitted=False,recovery_requested=False,stage="hold_before_left_base_relocation",task_progress="2/8，左底柱尚未调位",gate=test['execution_gate'],next="现场按厂商规程恢复腰部通信和安全控制器，复查实际状态后重新规划。"))
