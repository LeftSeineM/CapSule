"""Run checked legacy SDK stages in one on-robot process."""
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import fcntl
import json
import math
import os
import socket
import subprocess
import sys
import time
import numpy as np
import x2robot
from x2robot.sdk import GripperPosition, HeadPose, JointPositions, ManipulatorControlMode, RobotModeParam, RobotWorkMode
from legacy_setup_65 import BASE, BOOT, CONTROL, SERIAL, angles, confirmed, require
from sdk65_recording import Take

def serve(root):
    bot=x2robot.connect("x2://127.0.0.1:50051",model="quanta_x1")
    require(bot.system.get_static_info(timeout=2).device_sn==SERIAL,"identity")
    mode=ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS
    require(bot.robot_control.get_manipulator_control_mode(timeout=2).mode==mode,"joint mode")
    require(abs(bot.lift.get_lift_position(timeout=2).position-.5)<.004,"work height")
    take=Take(bot,root).start()
    log=root/"stages.jsonl"
    pool=ThreadPoolExecutor(max_workers=5)
    arms=(bot.left_arm,bot.right_arm)
    broken=False

    def stamp(event,**data):
        with log.open("a",encoding="utf8") as f:
            print(json.dumps(dict(event=event,wall=time.time(),monotonic=time.monotonic(),**data)),file=f,flush=True)

    def current():
        require(take.healthy(),"recording")
        values=bot.state.get_all_joint_states(timeout=.7)
        j=dict(zip(values.name,values.position,strict=True))
        q=np.asarray([[j[f"{s}_arm_joint{i}"] for i in range(1,7)] for s in ["left","right"]])
        g=[j["left_arm_gripper"],j["right_arm_gripper"]]
        require(np.isfinite(q).all() and all(map(math.isfinite,g)) and abs(j["lift_joint"]-.5)<.003,"feedback")
        return q,g,j

    def capture(name):
        cameras={"head":bot.head_camera.get_rgb_image,"left":bot.left_arm_camera.get_raw_image,
                 "right":bot.right_arm_camera.get_raw_image,"depth":bot.head_camera.get_depth_image}
        futures={k:pool.submit(f,timeout=2) for k,f in cameras.items()}
        for k,f in futures.items():
            r=f.result()
            (root/(name+"_"+k+(".bin" if k=="depth" else ".jpg"))).write_bytes(r.data)
        q,g,j=current()
        stamp("capture",name=name,q=q.tolist(),g=g,joints=j)
        return j

    def check_mode():
        require(bot.robot_control.get_manipulator_control_mode(timeout=1).mode==mode,"joint mode changed")
        current()

    def segment(req):
        path=np.asarray(req["path"],float)
        require(path.ndim==3 and path.shape[1:]==(2,6) and np.isfinite(path).all(),"invalid path")
        require(2<=len(path)<=20 and req["side"] in (0,1),"bad path")
        lo=np.asarray([-2.7925,0.,-2.7925,-1.5708,-1.5708,-1.9199])
        hi=np.asarray([2.7925,3.6652,0.,1.5708,1.5708,1.9199])
        s=req["side"]
        require(np.all(path[:,s]>=lo) and np.all(path[:,s]<=hi),"joint limit")
        require(np.max(abs(path[:,1-s]-path[0,1-s]))<.001,"idle arm has targets")
        speed=float(req["speed"])
        require(.05<=speed<=.24,"bad speed")
        start,_,_=current()
        require(np.max(abs(start-path[0]))<.03,"start mismatch")
        for a,b in zip(path,path[1:]):
            ticks=math.ceil(max(.60,1.875*np.max(abs(b[s]-a[s]))/speed)/.035)
            previous=a[s]
            for i in range(ticks+1):
                t=time.monotonic()
                if i%4==0:
                    q,grip,_=current()
                    require(np.max(abs(q[s]-previous))<.085 and np.max(abs(q[1-s]-a[1-s]))<.024,
                            "joint following")
                    if "grip" in req:
                        require(req["grip"][0]<=grip[s]<=req["grip"][1],"hold changed")
                u=i/ticks
                previous=a[s]+(b[s]-a[s])*u**3*(10+u*(-15+6*u))
                confirmed(arms[s].set_joint_positions(JointPositions(positions=previous.tolist()),timeout=.6))
                time.sleep(max(.0,.035-(time.monotonic()-t)))
            time.sleep(.3)
            actual,_,_=current()
            require(np.max(abs(actual-b))<.035,"endpoint following")
            stamp("endpoint",q=actual.tolist(),target=b.tolist())

    confirmed(bot.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.SDK),timeout=4))
    check_mode()
    current()
    confirmed(bot.head.set_pose(HeadPose(pitch=.179474,yaw=0.),timeout=3))
    for i in range(30):
        j=current()[2]
        if abs(j["head_pitch_joint"]-.179)<.003 and abs(j["head_yaw_joint"])<.003:
            break
        time.sleep(.15)
    else:
        raise RuntimeError("head did not reach working pose")
    capture("start")
    stamp("ready",pid=os.getpid())
    while True:
        for req_path in sorted(root.glob("cmd-*.json")):
            ident=req_path.stem[4:]
            if not ident.isalnum():
                continue
            done=root/(ident+".result")
            if done.exists():
                continue
            receipt={"ok":False}
            with done.open("x",encoding="utf8") as f:
                try:
                    r=json.loads(req_path.read_bytes())
                    require(0<=time.time()-req_path.stat().st_mtime<20,"stale stage")
                    if r["op"]=="capture":
                        j=capture(ident)
                        receipt={"ok":True,"joints":j}
                    elif r["op"]=="finish":
                        receipt={"ok":True,"recording":take.finish()}
                    else:
                        require(not broken,"motion stopped")
                        check_mode()
                        if r["op"]=="segment":
                            segment(r)
                        elif r["op"]=="grip":
                            s=r["side"]
                            require(s in (0,1) and r["target"] in (.24,.79),"invalid grip")
                            jaw=(bot.left_gripper,bot.right_gripper)[s]
                            confirmed(jaw.set_position(GripperPosition(position=r["target"]),timeout=3))
                            time.sleep(.6)
                        else:
                            raise ValueError("invalid stage")
                        receipt={"ok":True,"joints":capture(ident)}
                except Exception as e:
                    broken=True
                    receipt={"ok":False,"error":str(e)}
                json.dump(receipt,f)
                stamp("result", id=ident, **receipt)
        time.sleep(.06)

if __name__=="__main__":
    require(socket.gethostname()=="CONFIGURE_DEVICE_HOST","host")
    require(Path("/proc/sys/kernel/random/boot_id").read_text().strip()==BOOT,"boot")
    with (CONTROL/"owner.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        peers=subprocess.check_output(["ss","-Htn","state","established","( sport = :50051 or dport = :50051 )"],
                                      timeout=2,text=True)
        require(not peers.strip(),"SDK session still held")
        serve(BASE/"legacy65-1213-tower")
