"""Offline timing audit only. Reads the two archived hardware incidents and SDK traces."""
from pathlib import Path
from datetime import datetime
import json
import hashlib

base=Path(__file__).resolve().parent
history=base.parents[1]/'AAAA成果展示'/'木块抓取真机首测'
digests={}
def read(path):
    data=path.read_bytes()
    digests[path.name]=hashlib.sha256(data).hexdigest()
    return data.decode('utf-8-sig')
def dt(line):
    return datetime.fromisoformat(line.split()[0].replace("Z","+00:00"))
def ms(a,b):
    return round((dt(b)-dt(a)).total_seconds()*1000,3)

def main():
    usb=json.loads(read(history/'从臂B_PCAN首次故障证据.json'))
    can=json.loads(read(history/'从臂B_CANopen两次故障日志.json'))
    reports=[]
    for k in ('first','second'):
        u=usb[k]
        tx=u['usb_tx_errors'][0]
        kernel=u['kernel_or_system_events']
        audio=max((s for s in kernel if '3-1.3: USB disconnect' in s and dt(s)<dt(tx)),key=dt)
        bus=next(s for s in kernel if '3-1.4: USB disconnect' in s)
        master=can[k]['ex001-lift_waist-1']
        missed=next(s for s in master if '100 consecutive TPDO' in s)
        fail=next(s for s in can[k]['ex001-ex001_app-1'] if 'received data timeout' in s)
        reconnect=next(s for s in master if "Failed to open cmd service 'canopen_master/rpdo'" in s)
        reports.append(dict(audio_disconnect_to_first_tx_error_ms=ms(audio,tx),
                     first_tx_error_to_misses_ms=ms(tx,missed),misses_to_timeout_ms=ms(missed,fail),
                     timeout_to_reconnect_failure_ms=ms(fail,reconnect),timeout_to_usb_disconnect_ms=ms(fail,bus),
                     audio_bandwidth_warnings=sum('Not enough bandwidth' in line and '3-1.3:' in line for line in kernel),
                     source_events=[audio,tx,missed,fail,reconnect,bus]))
    rx=json.loads(read(history/'从臂B_原接线60秒测试.json'))['summary']['counters_delta']
    rpc=json.loads(read(base/'65_rpc_audit.json'))
    prefix=json.loads(read(base/'65_sol_prefix.json'))
    lag=sum(item['seconds_to_dispatch'] for item in prefix['records'])
    times={r['event']:r['ts'] for r in map(json.loads,read(base/'65_sol_events.jsonl').splitlines())}
    def interval(start,end):return round(times[end]-times[start],3)
    result=dict(usb_incidents=reports,passive_test=rx,
        sdk={k:{f:rpc[k][f] for f in ('mode_calls_before_first_command','observed_active_by_first_command','rpc_results')} for k in ('control','failure')},
        failure_first_approach_calls=rpc['failure']['left_position_rpc_count']-rpc['failure']['after_work_mode_retry'],
        failure_retry_calls=rpc['failure']['after_work_mode_retry'],
        first_approach_to_guard_s=interval('left_base_approach_segment','left_base_approach_stopped'),
        first_guard_to_second_guard_s=interval('left_base_approach_stopped','resume_tracking_probe_stopped'),
        standalone_calls=dict(total_s=prefix['elapsed'],capture_to_accept_sum_s=round(lag,3),
              capture_to_accept_pct=round(100*lag/prefix['elapsed'],2),pure_inference_s=None),
        sha256=digests)
    (base/'65_stop_review.json').write_text(json.dumps(result,indent=2,ensure_ascii=False)+'\n',encoding='utf8')
    for row in reports: print({k:v for k,v in row.items() if k!='source_events'})
    print({k:v for k,v in result.items() if k not in ('usb_incidents','sdk','sha256')})
if __name__=='__main__': main()
