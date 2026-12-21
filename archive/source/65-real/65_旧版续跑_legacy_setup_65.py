"""Vendor SDK startup sequence used by the previous EX001 work-position run."""
from pathlib import Path
from datetime import datetime, timezone
import fcntl
import hashlib
import json
import math
import socket
import subprocess
import sys
import time

import x2robot
from x2robot.sdk import (
    LiftPosition, ManipulatorControlMode, ManipulatorControlModeParam,
    RobotModeParam, RobotWorkMode,
)
from sdk65_recording import Take

SERIAL = "CONFIGURE_DEVICE_SERIAL"
BOOT = "10346baa-ba52-4c75-8ef0-6dc25b514dbe"
BASE = Path.home() / "cap_runs"
CONTROL = BASE / ".sdk65"


def require(condition, reason):
    if not condition:
        raise RuntimeError(reason)


def angles(client):
    sample = client.state.get_all_joint_states(timeout=2)
    values = dict(zip(sample.name, sample.position, strict=True))
    q = [values[f"{side}_arm_joint{i}"] for side in ("left", "right") for i in range(1, 7)]
    require(len(values) == len(sample.name) and all(map(math.isfinite, q)), "invalid readback")
    return q


def confirmed(reply):
    require(reply.is_success, str(getattr(reply, "error_message", "SDK denied")))


def run(client, take, from_home=False):
    start = time.monotonic()
    take.root.mkdir(mode=0o700, exist_ok=False)
    with (take.root / "setup.jsonl").open("x", encoding="utf-8") as log:
        def note(event, **data):
            row = dict(event=event, wall=time.time(), elapsed_s=time.monotonic()-start, **data)
            print(json.dumps(row), file=log, flush=True)
            print(json.dumps(row), flush=True)

        def ready():
            require(take.healthy(), "three-view recording interrupted")

        try:
            take.start()
            q0 = angles(client)
            time.sleep(.2)
            require(max(abs(a-b) for a,b in zip(q0,angles(client),strict=True)) < .008, "arms moving")
            h0 = client.lift.get_lift_position(timeout=2).position
            require(abs(h0-.78)<.015 and max(map(abs,q0))<.15, "startup posture changed")
            note("before", height_m=h0, joints=q0)
            ready()
            confirmed(client.system.set_work_mode(RobotModeParam(mode=RobotWorkMode.SDK),timeout=5))
            ready()
            if not from_home:
                note("home_request")
                confirmed(client.robot_control.homing(timeout=20))
            for _ in range(3):
                ready()
                q = angles(client)
                require(max(map(abs,q))<.06, "arms outside normal home range")
                time.sleep(.15)
            require(abs(client.lift.get_lift_position(timeout=2).position-h0)<.005, "unexpected lift change while homing")
            note("home_verified",joints=q)
            mode = ManipulatorControlMode.MANIPULATOR_JOINT_POSITIONS
            ready()
            switch = time.time()
            confirmed(client.robot_control.set_manipulator_control_mode(ManipulatorControlModeParam(mode=mode),timeout=5))
            require(client.robot_control.get_manipulator_control_mode(timeout=2).mode==mode,"joint mode readback mismatch")
            results = subprocess.check_output(["docker","logs","--timestamps","--tail","180","ex001-ex001_app-1"],
                                             stderr=subprocess.STDOUT,text=True,timeout=3)
            actual = [row for row in results.splitlines() if "evaluate_switch_result] Activated controllers:" in row]
            require(actual and datetime.fromisoformat(actual[-1].split()[0]).timestamp() >= switch-120
                    and all(name in actual[-1] for name in ("left_arm_joint_controller","right_arm_joint_controller",
                                                            "lift_absolute_movej_controller")),
                    "controller activation absent")
            note("controller_verified", evidence=actual[-1])
            base = angles(client)
            require(max(map(abs,base))<.06, "arms left home range")
            ready()
            note("lift_request", target_m=.5)
            confirmed(client.lift.set_lift_position(LiftPosition(position=.5),timeout=6))
            stable = 0
            prior = h0
            end = time.monotonic()+22
            while time.monotonic()<end:
                ready()
                h = client.lift.get_lift_position(timeout=2).position
                q = angles(client)
                require(.495<=h<=prior+.005, "lift outside descending range")
                require(max(abs(a-b) for a,b in zip(q,base,strict=True))<.025, "non-lift motion")
                stable=stable+1 if abs(h-.5)<.005 else 0
                note("lift_readback", height_m=h, stable=stable)
                if stable>=3:
                    for name, get in {"head":client.head_camera.get_rgb_image,
                                      "left":client.left_arm_camera.get_raw_image,
                                      "right":client.right_arm_camera.get_raw_image,
                                      "depth":client.head_camera.get_depth_image}.items():
                        image=get(timeout=2)
                        stamp=image.header.stamp.sec+image.header.stamp.nanosec*1e-9
                        require(0<=time.time()-stamp<.30,"stale final image")
                        data=bytes(image.data)
                        (take.root/(name+(".bin" if name=="depth" else ".jpg"))).write_bytes(data)
                        note("frame", camera=name, stamp=stamp, sha256=hashlib.sha256(data).hexdigest())
                    note("working_height_verified", height_m=h, joints=q)
                    break
                prior=h
                time.sleep(.23)
            else:
                raise RuntimeError("height did not settle")
        except Exception as exc:
            note("blocked",reason=str(exc))
        finally:
            if take.started:
                try:
                    note("recording_sealed", result=take.finish())
                except Exception as exc:
                    note("recording_fault", reason=str(exc))


if __name__ == "__main__":
    name = sys.argv[1]
    require(name.startswith("legacy65-") and name.replace("-","").isalnum(),"invalid recording ID")
    require(socket.gethostname()=="CONFIGURE_DEVICE_HOST","wrong host")
    require(Path("/proc/sys/kernel/random/boot_id").read_text().strip()==BOOT,"boot changed")
    with (CONTROL/"owner.lock").open("a") as lock:
        fcntl.flock(lock,fcntl.LOCK_EX|fcntl.LOCK_NB)
        peers=subprocess.check_output(["ss","-Htn","state","established",
            "( sport = :50051 or dport = :50051 )"],text=True,timeout=2)
        require(not peers.strip(),"another SDK client is connected")
        robot=x2robot.connect("x2://127.0.0.1:50051",model="quanta_x1")
        require(robot.system.get_static_info(timeout=3).device_sn==SERIAL,"wrong robot")
        run(robot,Take(robot,BASE/name),sys.argv[2:]==["--from-home"])
        # Maintain the SDK heartbeat and vendor state during the experiment handoff.
        while True:
            time.sleep(1)
