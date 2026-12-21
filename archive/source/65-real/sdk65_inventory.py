"""Build a coverage sheet. A reflected method is never counted as a hardware pass."""
from collections import Counter
from pathlib import Path
import csv,json
from sdk65_control import catalog, MANIFEST
BASE=Path(__file__).resolve().parent
NAMES={
 'read':'read 单次取数或截取一帧','session_owned':'驻留服务管理心跳',
 'outside_fixed_station':'非当前固定工位控制范围','not_bound':'仅列出，尚未绑定调用',
 'onsite_recovery':'现场恢复，未开放远程解除','emergency_stop':'独立急停请求，须现场核验',
 'reviewed_sdk':'启用 SDK 工作模式','reviewed_joint_mode':'关节模式切换与实际控制器验收',
 'reviewed_home':'厂商归位','reviewed_head':'头部姿态','reviewed_lift':'升降柱绝对高度',
 'reviewed_trajectory':'单臂或双臂关节轨迹','reviewed_grip':'单爪或双爪',
 'reviewed_pose_via_ik':'使用 IK 计算关节候选，未直通末端写入'}
def build(checked):
    table=catalog()
    online=BASE/"65_control_live_catalog.json"
    if online.exists():
        actual=json.loads(online.read_bytes())["methods"]
        assert set(table)==set(actual)
        assert all(table[k]['route']==actual[k]['route'] for k in actual)
        table=actual
    known=set(checked)
    assert known<=table.keys(),known-table.keys()
    result=Counter()
    with (BASE/'65_Sol接口清单.csv').open('w',newline='',encoding='utf-8-sig') as f:
        writer=csv.writer(f)
        writer.writerow(["组件","厂商接口","服务路径","本版实机验证","实测耗时(ms)","SDK 函数签名","说明"])
        for k,row in table.items():
            route=row["route"]
            decision=checked.get(k,{}).get("status","未实测")
            if route.startswith("reviewed_") and route!="reviewed_pose_via_ik":
                entry="preflight → run → result / "+route[9:]
            elif route=="read": entry="read "+k
            elif route=="reviewed_pose_via_ik":entry="ik → trajectory"
            else:entry=route
            note=checked.get(k,{}).get("note","")
            if row["prior_timeout"] and k not in known:note='历史查询超时'
            writer.writerow([k.split('.')[0],k,entry,decision,checked.get(k,{}).get('ms',''),row['signature'],NAMES[route]+('。'+note if note else '')])
            result[decision]+=1
    summary=dict(sdk=MANIFEST["installed_sdk_version"],components=len(MANIFEST["services"]),total=len(table),
                 routes=Counter(x['route'] for x in table.values()),real_hardware=result)
    (BASE/'65_interface_coverage.json').write_text(json.dumps(summary,indent=2,ensure_ascii=False),encoding='utf8')
    print(summary)
def verified():
    records={}
    session=json.loads((BASE/'65_control_live_summary.json').read_bytes())['session']
    for p in (BASE/'65_control_live_coverage.jsonl',BASE/'65_control_extra_coverage.jsonl'):
        if not p.exists():continue
        data=[json.loads(l) for l in p.read_bytes().splitlines() if l.strip()]
        assert data[0]['session']==session and data[-1]['session']==session
        for row in data:
            if row.get('event')!='method' or 'success' not in row:continue
            assert row['session']==session
            key=row['method']
            assert key not in records
            note=str(row.get('error_code') or '')
            if row['success']:
                label='有回执'
                if key.endswith('_stream') or key.startswith('tf.'):note='抽取一帧或一批'
            elif 'DEADLINE_EXCEEDED' in note:label='超时'
            elif 'UNIMPLEMENTED' in note:label='设备未实现'
            else:label='未读通'
            records[key]=dict(status=label,note=note,ms=round(row['elapsed_ms'],2))
    (BASE/'65_control_verified_methods.json').write_text(json.dumps(records,indent=2,ensure_ascii=False),encoding='utf-8')
    return records

if __name__=='__main__':
    build(verified())
