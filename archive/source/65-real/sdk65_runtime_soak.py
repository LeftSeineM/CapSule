"""Offline communication regression. Camera clock and transport are substitutes, not a robot run."""
from pathlib import Path
from tempfile import TemporaryDirectory
import time
import json
from unittest.mock import Mock
from types import SimpleNamespace as Obj
from test_sdk65_recording import Camera
from sdk65_runtime import Runtime, Owner, SERIAL


def verify():
    client=Mock()
    client.head_camera=Camera('head')
    client.left_arm_camera=Camera('left')
    client.right_arm_camera=Camera('right')
    client.system.get_static_info.return_value.device_sn=SERIAL
    names=[s+'_arm_joint'+str(i) for s in ('left','right') for i in range(1,7)]
    names+=['left_arm_gripper','right_arm_gripper','lift_joint']
    client.state.get_all_joint_states.return_value=Obj(name=names,position=[0.]*14+[.5])
    client.robot_control.get_manipulator_control_mode.return_value.mode='MOCK'
    rows=[]
    with TemporaryDirectory() as d:
        path=Path(d)
        owner=Owner(client,path,lambda:'current','current')
        service=Runtime(path,owner=owner)
        def send(op, **kw):
            response=service.request(dict(op=op,session=owner.session,**kw))
            if not response['ok']:raise RuntimeError(response)
            return response['result']
        for i in range(20):
            key=f'take-{i}'
            start=time.monotonic()
            send('start',take=key)
            for _ in range(10):
                current=service.request(dict(op='status'))['result']
                assert current['session']==owner.session and current['state']['recording_healthy']
                send('observe')
                time.sleep(.006)
            capture=send('finish',take=key)
            assert capture['complete'] and not client.close.called
            assert not service.request(dict(op='finish',session=owner.session,take=key))['ok']
            assert send('observe')['sdk_reported_mode']=='MOCK'
            rows.append(dict(take=key,frames=[v['frames'] for v in capture['cameras'].values()],
                             mock_duration_s=round(time.monotonic()-start,3)))
        client.state.get_all_joint_states.side_effect=TimeoutError('injected')
        for _ in range(2):
            assert not service.request(dict(op='observe',session=owner.session))['ok']
        assert client.state.get_all_joint_states.call_count==221
        assert owner.fault is not None
        assert not client.robot_control.set_manipulator_control_mode.called and not client.close.called
        assert not client.left_arm.set_joint_positions.called and not client.right_arm.set_joint_positions.called
        return dict(kind='offline only: real archived JPEGs with synthetic transport, stamps, and joint values',
                    single_session=True,takes=rows,completed=len(rows),successful_reads=220,
                    duplicate_finish_rejections=len(rows),timeout_latched=True,
                    observed_reads_after_timeout=client.state.get_all_joint_states.call_count-221,
                    sdk_close_calls=client.close.call_count)


if __name__=='__main__':
    result=verify()
    Path(__file__).with_name('65_runtime_soak.json').write_text(json.dumps(result,indent=2),encoding='utf-8')
    print({k:v for k,v in result.items() if k!='takes'})
