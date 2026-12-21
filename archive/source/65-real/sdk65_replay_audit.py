"""Read-only cross-check of RPC, completed controller switches, and measured angles."""
from datetime import datetime, timezone,timedelta
from pathlib import Path
import json
import re
from collections import Counter

ROOT = Path(__file__).resolve().parent
RPC_TZ = timezone(timedelta(hours=8))  # Logs of this particular EX001 host.

def read(name):
    return (ROOT / name).read_text(encoding="utf-8-sig").splitlines()

def evaluate():
    events = [json.loads(s) for s in read("65_sol_events.jsonl")]
    at = {e["event"]: e for e in events}
    manager = []
    for line in read("65_timed_controller_manager.log"):
        match = re.search(r'evaluate_switch_result\] (Activated|Deactivated) controllers: \[([^]]*)\]',line)
        if match:
            manager.append((datetime.fromisoformat(line.split()[0]).timestamp(),match[1],set(match[2].split())))
    calls = {"control": [], "failure": []}
    for line in read("65_rpc_tracking_replay.txt"):
        if 'Counter(' in line or not line.strip():continue
        group, seq, start, finish, method, status, code = line.split()
        t = datetime.fromisoformat(start).replace(tzinfo=RPC_TZ).timestamp()
        calls[group].append((t,method,status,code))
    result = {}
    for key, tag in [('control','home_start'),('failure','resume_homing_start')]:
        batch = calls[key]
        t0 = at[tag]['ts']
        homes = [t for t,m,s,c in batch if m.endswith('/Homing')]
        if len(homes)!=1 or abs(homes[0]-t0)>.02:raise ValueError("Clock anchor mismatch")
        motors = [(t,m,s,c) for t,m,s,c in batch if m.endswith('/SetJointPositions')]
        active = set()
        transitions = []
        for t,action,names in sorted(manager):
            if t0<=t<=motors[0][0]:
                if action=="Activated":active.update(names)
                else:active.difference_update(names)
                transitions.append(dict(s=round(t-t0,4),action=action,names=sorted(names)))
        result[key] = dict(window_only=True,home_clock_offset_s=round(homes[0]-t0,6),
            mode_calls_before_first_command=sum(m.endswith('/SetManipulatorControlMode') and t0<t<motors[0][0] for t,m,s,c in batch),
            observed_transitions=transitions,observed_active_by_first_command=sorted(active),
            left_position_rpc_count=len(motors),rpc_results=dict(Counter(s for t,m,s,c in motors)))
    ref = at["resume_home_confirmed"]["angles"]
    q0 = [ref[f"left_arm_joint{i}"] for i in range(1,7)]
    retry=at['resume_posthome_work_rebind_start']['ts']
    result['failure']['after_work_mode_retry']=sum(m.endswith('/SetJointPositions') and t>retry for t,m,s,c in calls['failure'])
    result["left_arm_endpoint_delta_rad"] = {tag:max(abs(a-b) for a,b in zip(q0,at[tag]["q"],strict=True))
        for tag in ("left_base_stop_readback","resume_tracking_probe_stopped","resume_final_empty_hold")}
    result["queue_disposition"]="not observable from RPC success"
    return result

if __name__=="__main__":
    report=evaluate()
    (ROOT/"65_rpc_audit.json").write_text(json.dumps(report,indent=2)+"\n",encoding="utf8")
    print(json.dumps(report,indent=2))
