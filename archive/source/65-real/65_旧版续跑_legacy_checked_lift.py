"""Trial lift from the measured grasp pose, using the vendor joint RPC."""
from pathlib import Path
import json
import re
import sys
import time
import numpy as np
from x2robot.channel_manager import RobotChannelManager
from x2robot.sdk import (LeftArmControllerStub, LeftGripperControllerStub, StateStub, SystemStub, RobotControlStub,
                        JointPositions, GripperPosition, ManipulatorControlMode)

root=Path.home()/"cap_runs"/"legacy65-1213-tower"
rows=[json.loads(l) for l in (root/"stages.jsonl").read_bytes().splitlines()]
assert any(r.get("id")=="flift" and r.get("error")=="start mismatch" for r in rows)
name=sys.argv[1] if len(sys.argv)==2 else "replanned_lift"
assert re.fullmatch(r"[a-z_]{4,24}",name)
plan=json.loads((root/(name+".json")).read_bytes())
points=plan["path"] if "path" in plan else [plan["start"],plan["goal"]]
a=np.asarray(points[0],float)
manager=RobotChannelManager("127.0.0.1:50051")
sensor=manager.get_channel("sensor")
system=SystemStub(sensor)
state=StateStub(sensor)
control=RobotControlStub(sensor)
arm=LeftArmControllerStub(manager.get_channel("left_arm"))
grip_range=(.70,.87) if name.startswith("retreat_empty") else (.29,.37)
archive=root.with_name(root.name+"-retreat") if name=="retreat_empty_final" else root

def verify(previous,tolerance):
    raw=state.get_all_joint_states(timeout=.7)
    j=dict(zip(raw.name,raw.position,strict=True))
    q=np.array([[j[f"{s}_arm_joint{i}"] for i in range(1,7)] for s in ("left","right")])
    assert np.isfinite(q).all() and np.max(abs(q[0]-previous))<tolerance and np.max(abs(q[1]-a[1]))<.024
    assert grip_range[0] <= j["left_arm_gripper"] <= grip_range[1] and abs(j["lift_joint"]-.5)<.003
    for name in ("head","left_arm","right_arm"):
        idx=archive/"sdk_camera_originals"/(name+"_rgb_stream_timestamps.jsonl")
        with idx.open("rb") as f:
            f.seek(-1000,2)
            latest=json.loads(f.read().splitlines()[-1])
        assert 0<=time.time()-latest["wall"]<.30
    return q,j

try:
    assert system.get_static_info(timeout=2).device_sn=="CONFIGURE_DEVICE_SERIAL"
    assert control.get_manipulator_control_mode(timeout=1).mode==ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS
    assert a.shape==(2,6) and 2<=len(points)<=7
    origin=a.copy()
    verify(a[0],.014)
    with (root/(name+"_result.jsonl")).open("x",encoding="utf8") as f:
        previous_target=origin
        for item in points[1:]:
            b=np.asarray(item,float)
            assert b.shape==(2,6) and np.max(abs(previous_target[0]-b[0]))<1.4 and np.max(abs(origin[1]-b[1]))<.003
            assert np.all(b[0]>=np.array([-2.7925,0.,-2.7925,-1.5708,-1.5708,-1.9199]))
            assert np.all(b[0]<=np.array([2.7925,3.6652,0.,1.5708,1.5708,1.9199]))
            previous_target=b
        if name=="release_and_raise":
            assert (root/"place_descent_result.jsonl").is_file()
            verify(a[0],.014)
            print(json.dumps(dict(event="release_requested",wall=time.time())),file=f,flush=True)
            reply=LeftGripperControllerStub(sensor).set_position(GripperPosition(position=.79),timeout=3)
            assert reply.is_success
            time.sleep(.60)
            grip_range=(.70,.87)
            verify(a[0],.024)
        for item in points[1:]:
            b=np.asarray(item,float)
            print(json.dumps(dict(event="segment_start",wall=time.time(),start=a.tolist(),goal=b.tolist())),file=f,flush=True)
            ticks=max(30,int(np.ceil(1.875*np.max(abs(b[0]-a[0]))/(.19*.035))))
            previous=a[0]
            for k in range(ticks+1):
                start=time.monotonic()
                if k%4==0:
                    verify(previous,.08)
                s=k/ticks
                previous=a[0]+(b[0]-a[0])*s**3*(10+s*(-15+6*s))
                reply=arm.set_joint_positions(JointPositions(positions=previous.tolist()),timeout=.6)
                assert reply.is_success
                time.sleep(max(0,.035-(time.monotonic()-start)))
            time.sleep(.4)
            q,j=verify(b[0],.035)
            print(json.dumps(dict(event="segment_arrived",wall=time.time(),actual=q.tolist(),
                                  grip=j["left_arm_gripper"])),file=f,flush=True)
            a=b
finally:
    manager.close_all()
