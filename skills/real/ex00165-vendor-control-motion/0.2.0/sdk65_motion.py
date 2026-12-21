"""In-process EX001 dispatch, fixed-base profile. Sol selects a previously reviewed stage.
The local planner owns the evidence files. The IPC caller cannot submit SDK arguments.
No arbitrary Python/RPC, recovery from e-stop, implicit retries or automatic motion.
"""
from __future__ import annotations
import hashlib
import json
import math
import os
from pathlib import Path
import re
import stat
import subprocess
import time
from concurrent.futures import ThreadPoolExecutor

from sdk65_runtime import ensure, Fault, SERIAL, NAME
from guarded_tower_executor import latest_transition, verify_joint_transition

ARMS=("left","right")
LIMIT=json.loads(Path(__file__).with_name("calibration.json").read_bytes())["limits"]
METHODS={
    "system.set_work_mode":"sdk",
    "robot_control.homing":"home",
    "robot_control.set_manipulator_control_mode":"joint_mode",
    "lift.set_lift_position":"lift",
    "head.set_pose":"head",
    **{s+"_gripper.set_position":"grip" for s in ARMS},
    **{s+"_arm.set_joint_positions":"trajectory" for s in ARMS},
    **{s+"_arm.set_end_pose":"pose_via_ik" for s in ARMS},
}
REQUIRED={"identity","fresh_scene","stationary","health","isolation","estop_supervision",
          "controller_generation","no_pending_targets","swept_volume","cables","payload"}
DIGEST=re.compile(r"[a-f0-9]{64}")


def number(x):
    return type(x) in (int,float) and math.isfinite(x)


def vector(x,n):
    return type(x) is list and len(x)==n and all(number(a) for a in x)


def canonical(payload):
    return json.dumps(payload,sort_keys=True,separators=(",",":"),allow_nan=False).encode()


def digest(payload):
    return hashlib.sha256(canonical(payload)).hexdigest()


def private_json(folder,key):
    ensure(NAME.fullmatch(key) and not folder.is_symlink(),"invalid artifact ID")
    path=folder/(key+".json")
    with os.fdopen(os.open(path,os.O_RDONLY|os.O_NOFOLLOW|os.O_NONBLOCK),"rb") as f:
        s=os.fstat(f.fileno())
        ensure(stat.S_ISREG(s.st_mode) and s.st_uid==os.getuid() and not s.st_mode&0o077
               and s.st_nlink==1 and s.st_size<=2**20,"untrusted artifact")
        return json.loads(f.read(2**20+1))


def service_logs(since):
    # Passive diagnostic evidence only. Never calls a controller through ROS.
    return subprocess.check_output(["docker","logs","--timestamps","--since",str(max(0,int(since)-1)),
        "ex001-ex001_app-1"],stderr=subprocess.STDOUT,timeout=2,text=True).splitlines()


def home_exit_samples(positions, side="both"):
    """A fixed empty-arm departure from home. The caller must review the entire sweep."""
    ensure(vector(positions,17), 'missing complete home observation')
    start = positions[:12]
    ensure(side in (*ARMS,"both"),"invalid departure side")
    ensure(all(-.02 <= x <= .02 for x in positions[12:14]), 'closed jaws required')
    ensure(abs(positions[14]-.5) < .002, 'home departure calibration height')
    target = start.copy()
    for index, value in enumerate(start):
        axis = index % 6
        low, high = LIMIT[0][axis], LIMIT[1][axis]
        ensure(low <= value <= high, 'home outside joint limits')
        if side not in ('both',ARMS[index//6]):
            continue
        ensure(abs(value)<.06, 'moving arm must start at home')
        if axis in (1, 2):
            target[index] = min(high-.036, max(low+.036, value))
        ensure(low+.03 < target[index] < high-.03, 'invalid departure target')
    ensure(target != start, 'already inside working range')
    rows = []
    for step in range(31):
        t = step / 30
        blend = t**3 * (10 + t * (-15 + 6*t))
        row = [a + (b-a)*blend for a,b in zip(start,target)]
        if rows:
            for a,b,final in zip(rows[-1],row,target):
                ensure(min(a,final) <= b <= max(a,final) and abs(a-b) <= .035*.10,
                       'non-monotone or fast departure')
        rows.append(row)
    return rows


def check_shape(command):
    op=command.get("kind")
    side=command.get("side")
    if op=="home_exit":
        ensure(set(command)=={"kind","side"} and side in (*ARMS,"both"),"explicit departure side required")
    elif op in ("home","sdk","joint_mode"):
        ensure(set(command)=={"kind"},"unexpected arguments")
    elif op=="lift":
        ensure(set(command)=={"kind","meters"} and number(command["meters"])
               and 0<=command["meters"]<=.78,"invalid lift height")
    elif op=="head":
        ensure(set(command)=={"kind","degrees"} and vector(command["degrees"],2),"expected pitch,yaw degrees")
    elif op=="grip":
        ensure(set(command)=={"kind","side","radians","accepted"} and side in (*ARMS,"both"),"invalid grip")
        ensure(number(command["radians"]) and 0<=command["radians"]<=.80 and
               vector(command["accepted"],2) and -.02<=command["accepted"][0]<command["accepted"][1]<=.87,
               "invalid G gripper target or acceptance range")
    elif op=="trajectory":
        ensure(set(command)=={"kind","side","samples","period_s","grip_ranges"} and side in (*ARMS,"both"),
               "invalid trajectory")
        path=command["samples"]
        period=command["period_s"]
        ensure(type(path) is list and 2<=len(path)<=2000 and number(period) and .025<=period<=.05,
               "unreviewed sample count or period")
        ensure(type(command["grip_ranges"]) is list and len(command["grip_ranges"])==2 and
               all(vector(v,2) and -.02<=v[0]<v[1]<=.87 for v in command["grip_ranges"]),"invalid grip bounds")
        for i,row in enumerate(path):
            ensure(vector(row,12),"two six-axis targets required")
            for k,x in enumerate(row):
                lo,hi=LIMIT[0][k%6],LIMIT[1][k%6]
                if side in ("both",ARMS[k//6]):
                    ensure(lo+.03<x<hi-.03,"joint margin")
                else:
                    ensure(lo<=x<=hi and x==path[0][k],"idle arm must remain fixed")
                if i:ensure(abs(x-path[i-1][k])<=period*.30,"excessive joint increment")
    else: raise Fault("unsupported action for fixed-base station")
    return op


def validate(plan,proof,owner,now):
    ensure(set(plan)=={"session","generation","serial","take","issued","expires","start","command"},
           "invalid plan schema")
    ensure(plan["serial"]==SERIAL and plan["session"]==owner.session
           and plan["generation"]==list(owner.expected),"stale or foreign plan")
    ensure(owner.take and owner.take.healthy() and plan["take"]==owner.take.root.name,"current recording required")
    ensure(number(plan["issued"]) and number(plan["expires"]) and
           plan["issued"]<=now<=plan["expires"]<=plan["issued"]+15,"expired plan")
    ensure(vector(plan["start"],17),"expected 12 arm, two jaw, lift, head pitch and yaw values")
    op=check_shape(plan["command"])
    ensure(proof["plan_sha256"]==digest(plan) and number(proof["wall"]) and
           plan["issued"]<=proof["wall"]<=now and now-proof["wall"]<=3.0,
           "absent or stale review")
    ensure(type(proof["checks"]) is dict and REQUIRED<=set(proof["checks"])
           and all(v is True for v in proof["checks"].values()),"site checks incomplete")
    ensure(DIGEST.fullmatch(proof["evidence_sha256"]),"missing evidence digest")
    if op in ("home","lift","sdk","joint_mode","home_exit"):
        ensure(proof["checks"].get("empty_jaws") is True,"verified empty jaws required")
    if op == 'home_exit':
        ensure(proof['checks'].get('home_exit_sweep') is True,'missing home departure sweep')
        home_exit_samples(plan['start'],plan['command']['side'])
    if op=="lift":
        ensure(max(map(abs,plan["start"][:12]))<.06,"lift requires confirmed home")
    if op=="trajectory":
        ensure(max(abs(a-b) for a,b in zip(plan["command"]["samples"][0],plan["start"][:12]))<.004,
               "trajectory start differs from plan")
    return op


def state(client,stationary=True):
    reading=client.state.get_all_joint_states(timeout=.8)
    data=dict(zip(reading.name,reading.position,strict=True))
    keys=[s+"_arm_joint"+str(i) for s in ARMS for i in range(1,7)]
    keys+=["left_arm_gripper","right_arm_gripper","lift_joint","head_pitch_joint","head_yaw_joint"]
    q=[float(data[k]) for k in keys]
    ensure(vector(q,17),"invalid encoders")
    if stationary:
        from sdk_checks import stationary_tf
        t,tf,_=stationary_tf(client)
        ensure(0<=time.time()-t<.30 and all(abs(tf[k]-data[k])<.004 for k in keys[:14]),
               "inconsistent stationary joint readings")
        lift=client.lift.get_lift_position(timeout=.8).position
        ensure(abs(lift-q[14])<.002,"inconsistent lift")
    return q


def match(q,expected):
    ensure(max(abs(a-b) for a,b in zip(q,expected,strict=True))<.004
           and abs(q[14]-expected[14])<.002,"scene state changed since review")


def confirmed(reply):
    ensure(reply.is_success is True,"SDK rejected request: "+str(getattr(reply,"error_message",""))[:140])


def paired(client,side,device,method,messages,timeout):
    arms=ARMS if side=="both" else (side,)
    with ThreadPoolExecutor(max_workers=len(arms)) as pool:
        calls=[pool.submit(getattr(getattr(client,s+device),method),messages[s],timeout=timeout) for s in arms]
        for call in calls:confirmed(call.result())


class Motion:
    def __init__(self,owner,root,record,interrupted):
        self.owner=owner
        self.client=owner.client
        self.root=root
        self.log=record
        self.interrupted=interrupted
        self.work=False
        self.activation=None
        self.homed_here=False
        self.used=False

    def check(self):
        ensure(not self.interrupted.is_set() and not self.owner.fault,"stopped or faulted")
        ensure(self.owner.take is not None and self.owner.take.healthy(),"recorder unavailable")

    def inspect(self,key):
        self.owner.checked()
        self.check()
        plan=private_json(self.root/"plans",key)
        proof=private_json(self.root/"reviews",key)
        evidence=private_json(self.root/"evidence",key)
        ensure(proof["evidence_sha256"]==digest(evidence) and evidence["plan_sha256"]==digest(plan)
               and evidence["checks"]==proof["checks"] and evidence["wall"]==proof["wall"]
               and all(evidence.get(f) for f in ("geometry","health","clearance","controller")),
               "missing review records")
        op=validate(plan,proof,self.owner,time.time())
        if op!="sdk":ensure(self.work,"SDK work mode must be established by this session")
        if op=='home_exit':
            ensure(self.homed_here,'current session homing required')
            ensure(evidence['geometry'].get('samples_sha256') == digest(home_exit_samples(plan['start'],plan['command']['side'])),
                   'departure geometry does not match the measured path')
        if op in ("lift","trajectory","head","grip","home_exit"):
            from x2robot.sdk import ManipulatorControlMode as Mode
            ensure(self.activation is not None,"explicit joint-mode activation required after home")
            mode=self.client.robot_control.get_manipulator_control_mode(timeout=1).mode
            ensure(mode==Mode.MANIPULATOR_JOINT_POSITIONS,"SDK mode changed")
            t,activation=self.activation
            ensure(verify_joint_transition(service_logs(t),t)==activation,"controller changed")
        elif op=="sdk":ensure(not self.work,"already in SDK work mode")
        match(state(self.client),plan["start"])
        self.check()
        validate(plan,proof,self.owner,time.time())
        return plan,proof

    def execute(self,key,approved_hash):
        from x2robot import sdk
        plan,proof=self.inspect(key)
        ensure(digest(plan)==approved_hash,"reviewed plan changed")
        client=self.client
        cmd=plan["command"]
        op=cmd["kind"]
        q0=plan["start"]
        if op=='home_exit':
            cmd=dict(kind='trajectory',side=cmd['side'],samples=home_exit_samples(q0,cmd['side']),
                     period_s=.035,grip_ranges=[[-.02,.02],[-.02,.02]])
        if op!='joint_mode':
            self.homed_here=False
        self.log("dispatch",kind=op,plan_sha256=approved_hash)
        self.check()
        sent=time.time()
        validate(plan,proof,self.owner,sent)
        self.used=True
        if op=="sdk":
            confirmed(client.system.set_work_mode(sdk.RobotModeParam(mode=sdk.RobotWorkMode.SDK),timeout=4))
            self.work=True
            self.activation=None
        elif op=="home":
            self.activation=None
            confirmed(client.robot_control.homing(timeout=20))
            target,when,transition=latest_transition(service_logs(sent))
            ensure(target==11 and when>=sent and "dual_arm_joint_trajectory_controller" in transition.active,
                   "native homing controller not confirmed")
        elif op=="joint_mode":
            self.activation=None
            mode=sdk.ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS
            confirmed(client.robot_control.set_manipulator_control_mode(sdk.ManipulatorControlModeParam(mode=mode),timeout=4))
            switch=verify_joint_transition(service_logs(sent),sent)
            ensure("lift_absolute_movej_controller" in switch.active and
                   client.robot_control.get_manipulator_control_mode(timeout=1).mode==mode,
                   "joint and lift controller not confirmed")
            self.activation=(sent,switch)
        elif op=="lift":
            confirmed(client.lift.set_lift_position(sdk.LiftPosition(position=cmd["meters"]),timeout=6))
        elif op=="head":
            pitch,yaw=cmd["degrees"]
            confirmed(client.head.set_pose(sdk.HeadPose(pitch=pitch,yaw=yaw),timeout=3))
        elif op=="grip":
            paired(client,cmd["side"],"_gripper","set_position",
                   {s:sdk.GripperPosition(position=cmd["radians"]) for s in ARMS},3)
        elif op in ("trajectory","home_exit"):
            self.path(sdk,cmd,q0,departure=(op=='home_exit'))
        self.log("rpc_returned",kind=op)
        final=self.settle(cmd,q0)
        if op=='home':
            self.homed_here=True
        if op=='home_exit':
            ensure(all(LIMIT[0][k%6]+.03 < value < LIMIT[1][k%6]-.03
                       for k,value in enumerate(final[:12]) if cmd['side'] in ('both', ARMS[k//6])),
                   'home departure tracking incomplete')
        self.owner.checked()
        self.check()
        return {"kind":op,"verified_position":final}

    def path(self,sdk,cmd,q0,*,departure=False):
        deadline=time.monotonic()
        previous=q0[:12]
        for i,row in enumerate(cmd["samples"]):
            time.sleep(max(0.,deadline-time.monotonic()))
            self.check()
            q=state(self.client,False)
            ensure(time.monotonic()-deadline<cmd["period_s"],"missed trajectory deadline")
            follow_error=max(abs(a-b) for a,b in zip(previous,q[:12]))
            if departure:
                ensure(follow_error<.004,'home departure tracking error')
                ensure(all(LIMIT[0][k%6]<=x<=LIMIT[1][k%6] for k,x in enumerate(q[:12])),
                       'departure feedback outside joint limits')
            else:
                ensure(follow_error<.085,'joint following error')
            ensure(abs(q[14]-q0[14])<.002 and max(abs(a-b) for a,b in zip(q[15:],q0[15:]))<.017,
                   "lift/head moved")
            for j,(lo,hi) in enumerate(cmd["grip_ranges"]):
                ensure(lo<=q[12+j]<=hi,"grip changed")
                if cmd["side"] not in ("both",ARMS[j]):
                    ensure(max(abs(q[k]-q0[k]) for k in range(6*j,6*j+6))<.017,"idle arm moved")
            self.check()
            paired(self.client,cmd["side"],"_arm","set_joint_positions",
                   {s:sdk.JointPositions(positions=row[6*j:6*j+6]) for j,s in enumerate(ARMS)},.6)
            self.log("sample",index=i,actual_before=q,target=row)
            previous=row
            deadline+=cmd["period_s"]

    def settle(self,cmd,q0):
        op=cmd["kind"]
        until=time.monotonic()+(22 if op=="lift" else 4)
        stable=0
        prev=None
        while time.monotonic()<until:
            self.check()
            q=state(self.client,False)
            expected=list(q0)
            if op=="trajectory":expected[:12]=cmd["samples"][-1]
            if op=="home":expected[:14]=q[:14]
            if op=="head":expected[15:]=[math.radians(v) for v in cmd["degrees"]]
            if op=="lift":expected[14]=cmd["meters"]
            if op=="grip":
                for j,side in enumerate(ARMS):
                    if cmd["side"] in ("both",side):expected[12+j]=q[12+j]
            if op in ("sdk","joint_mode"):match(q,q0)
            if op not in ("trajectory","home"):
                ensure(max(abs(a-b) for a,b in zip(q[:12],q0[:12]))<.017,"unexpected arm movement")
            if op!="lift":ensure(abs(q[14]-q0[14])<.002,"unexpected lift movement")
            if op=="lift":
                ensure(min(q0[14],expected[14])-.005<=q[14]<=max(q0[14],expected[14])+.005,
                       "lift outside reviewed range")
                if prev:ensure((q[14]-prev[14])*(1 if expected[14]>=q0[14] else -1)>=-.003,"lift direction")
            if op!="head":ensure(max(abs(a-b) for a,b in zip(q[15:],q0[15:]))<.017,"unexpected head movement")
            if op!="home":ensure(max(abs(q[k]-expected[k]) for k in (12,13))<.017,"unexpected jaw movement")
            good=max(abs(a-b) for a,b in zip(q,expected))<.017 and abs(q[14]-expected[14])<.005
            if op=="home":good=good and max(map(abs,q[:12]))<.06
            if op=="grip":
                lo,hi=cmd["accepted"]
                good=good and all(lo<=q[12+j]<=hi for j,s in enumerate(ARMS) if cmd["side"] in ("both",s))
            if op=="trajectory":
                good=good and all(lo<=q[12+j]<=hi for j,(lo,hi) in enumerate(cmd["grip_ranges"]))
            stable=stable+1 if good and prev and max(abs(a-b) for a,b in zip(prev,q))<.004 else 0
            prev=q
            self.log("readback",q=q,stable=stable)
            if stable>=3:
                final=state(self.client)
                match(final,q)
                return final
            time.sleep(.10)
        raise Fault("no stable verified endpoint")
