"""Local EX001 session server. The socket never accepts motor, mode, reset or shell commands.
'monitor' inspects an existing recording without importing x2robot or sending heartbeats.
'owner' is for a clean supervised session, never for replacing a running recorder in place.
"""
from __future__ import annotations
import argparse
import json
import math
import os
from pathlib import Path
import re
import shutil
import socket
import socketserver
import subprocess
import sys
import time
import uuid
from contextlib import contextmanager

from sdk65_recording import CAMERAS, SERIAL, Take

HOST = os.environ.get("CAPSULE_EX001_HOST", "CONFIGURE_DEVICE_IDENTITY")
BASE = Path.home() / "cap_runs"
ROOT = BASE / ".sdk65"
NAME = re.compile(r"[A-Za-z0-9][A-Za-z0-9_-]{0,63}")
MAX_REQUEST = 2048


class Fault(RuntimeError):
    pass


def ensure(ok, reason):
    if not ok:
        raise Fault(reason)


def disk_sample(root):
    """Read only complete index lines. The existing recorder flushes every 15 frames."""
    samples = {}
    for key in CAMERAS:
        stem = root / "sdk_camera_originals" / (key + "_rgb_stream")
        path = stem.with_name(stem.name + "_timestamps.jsonl")
        with path.open("rb") as f:
            f.seek(max(0, os.fstat(f.fileno()).st_size - 4096))
            rows = f.read().split(b"\n")[:-1]
        ensure(rows, key + " no flushed timestamps")
        row = json.loads(rows[-1])
        stamp = row["stamp"]
        ns = stamp["sec"] * 10**9 + stamp["nanosec"]
        ensure(isinstance(ns, int) and ns > 0 and 0 <= stamp["nanosec"] < 10**9,
               key + " malformed stamp")
        samples[key] = (row["wall"], row["frame"], ns, stem.with_suffix(".pkl").stat().st_size)
    return samples


class IndexMonitor:
    """File liveness only. Never infer hardware readiness from index activity."""
    def __init__(self, root):
        self.root = root
        self.prev = {}
        self.seen = set()
        self.fault = None

    def poll(self):
        try:
            rows = disk_sample(self.root)
            now = time.time()
            info = {}
            for key, (wall, idx, ns, size) in rows.items():
                ensure(isinstance(idx,int) and idx >= 0 and size > 0, key + " empty")
                ensure(0 <= now-wall < .95 and 0 <= wall-ns/1e9 < .30, key + " stale")
                old = self.prev.get(key)
                if old:
                    if idx == old[1]:
                        ensure((wall, ns)==(old[0],old[2]) and size>=old[3],key+" inconsistent")
                    else:
                        ensure(idx>old[1] and ns>old[2] and wall>old[0] and size>=old[3],key+" regression")
                        self.seen.add(key)
                info[key] = dict(frame=idx, wall=wall, bytes=size, index_age_ms=round(1000*(now-wall),2),
                                 capture_to_disk_client_ms=round(1000*(wall-ns/1e9),2))
            self.prev = rows
            return dict(index_advancing=len(self.seen)==3 and not self.fault,
                        streams=info, fault=self.fault)
        except Exception as exc:
            self.fault = self.fault or str(exc)
            return dict(index_advancing=False, fault=self.fault)


def service_generation():
    boot = Path("/proc/sys/kernel/random/boot_id").read_text().strip()
    command = ["docker", "inspect", "--format",
               "{{.Id}} {{.State.StartedAt}} {{.State.Running}} {{.RestartCount}}",
               "ex001-sdk_server-1", "ex001-ex001_app-1"]
    lines = subprocess.check_output(command, timeout=2, text=True).splitlines()
    ensure(len(lines)==2 and all(" true " in line for line in lines), "vendor service unavailable")
    return (boot,*lines)


def exclusive_start():
    """Cooperative lock plus independent check for existing connections, not a fleet lease."""
    ensure(socket.gethostname()==HOST, "host identity mismatch")
    peers = subprocess.check_output(["ss","-Htn","state","established",
                                    "( sport = :50051 or dport = :50051 )"], timeout=2,text=True)
    ensure(not peers.strip(), "existing vendor connections; use monitor")
    generation = service_generation()
    from importlib.metadata import version
    ensure(version("x2robot")=="1.0.9", "unverified SDK release")
    import x2robot
    client=x2robot.connect("x2://127.0.0.1:50051",model="quanta_x1")
    return Owner(client, BASE, service_generation, generation)


class Owner:
    """One SDK client per process. No automatic reconnect, retry of writes or replay."""
    def __init__(self, client, base, generation, expected):
        self.client=client
        self.base=base
        self.generation=generation
        self.expected=expected
        self.take=None
        self.controller=None
        self.fault=None
        self.session=uuid.uuid4().hex
        self.last_check=0.
        self.last_mode=None
        self.last_feedback=None
        self.checked()

    def invalidate(self, reason):
        self.fault=self.fault or reason
        if self.controller is not None:
            self.controller.failed=True
        self.controller=None

    def checked(self):
        ensure(not self.fault, "session locked: "+str(self.fault))
        try:
            ensure(self.expected==self.generation(), "boot or vendor service changed")
            ensure(self.client.system.get_static_info(timeout=2).device_sn==SERIAL,"wrong serial")
            if self.take:
                ensure(self.take.healthy(),"recording unhealthy")
            self.last_check=time.monotonic()
        except Exception as exc:
            self.invalidate(str(exc))
            raise

    def start(self, name):
        ensure(self.take is None, "recording in progress")
        ensure(isinstance(name,str) and NAME.fullmatch(name), "invalid take ID")
        root=self.base/name
        ensure(not root.exists() and not root.is_symlink(), "take already exists")
        self.checked()
        ensure(shutil.disk_usage(self.base).free > 2**30, "insufficient disk")
        self.controller=None
        self.take=Take(self.client,root)
        try:
            self.take.start()
            self.checked()
        except Exception as exc:
            self.invalidate(str(exc))
            raise
        return dict(recording=name)

    def finish(self, name):
        ensure(self.take and self.take.root.name==name,"take ID mismatch")
        ensure(self.controller is None,"active control binding; finish denied")
        try:
            report=self.take.finish()
            self.take=None
            ensure(report["complete"],"recording incomplete")
            return report
        except Exception as exc:
            self.invalidate(str(exc))
            raise

    def observe(self):
        self.checked()
        try:
            msg=self.client.state.get_all_joint_states(timeout=1)
            names=list(msg.name)
            values=dict(zip(names,msg.position,strict=True))
            needed={s+"_arm_joint"+str(i) for s in ("left","right") for i in range(1,7)}
            needed.update(("left_arm_gripper","right_arm_gripper","lift_joint"))
            ensure(len(names)==len(values) and needed<=values.keys() and
                   all(math.isfinite(values[k]) for k in needed),"invalid feedback")
            try:
                mode=self.client.robot_control.get_manipulator_control_mode(timeout=1).mode
                self.last_mode=str(mode)
            except Exception as exc:
                if getattr(exc,"details",lambda:None)()!="Control mode is not set" or self.controller:
                    raise
                self.last_mode="UNSET"
            self.last_feedback=time.time()
            return dict(received_s=self.last_feedback, positions={k:values[k] for k in sorted(needed)},
                        sdk_reported_mode=self.last_mode, source_timestamp_verified=False)
        except Exception as exc:
            self.invalidate(str(exc))
            raise

    def bind_after_home(self, preconditions, log_reader, idle_right):
        """In-process skill integration only. Never supplied by the socket."""
        self.checked()
        ensure(self.take and self.take.healthy() and self.controller is None,
               "requires new recorded take without prior authorization")
        from sdk65_post import bind_trial
        try:
            binding=bind_trial(self.client,self.take,log_reader,idle_right)
            sample=binding.resume_after_homing(preconditions)
            self.checked()
            self.controller=binding
            return sample
        except Exception as exc:
            self.invalidate(str(exc))
            raise

    def run_stage(self, key, *args):
        """Internal only. No deferred targets: synchronous call with the existing executor."""
        self.checked()
        ensure(self.controller is not None and key in ("grip","segment"),"stage locked")
        try:
            output=getattr(self.controller,key)(*args)
            self.checked()
            return output
        except Exception as exc:
            self.invalidate(str(exc))
            raise

    def end_binding(self):
        if self.controller:
            self.controller.failed=True
        self.controller=None

    def status(self):
        if not self.fault:
            try: self.checked()
            except Exception: pass
        return dict(session=self.session, serial=SERIAL, fault=self.fault,
                    recording=self.take.root.name if self.take else None,
                    recording_healthy=bool(self.take and self.take.healthy()),
                    stage_bound=bool(self.controller and not self.controller.failed),
                    last_feedback=self.last_feedback,
                    sdk_reported_mode=self.last_mode)


class Runtime:
    def __init__(self, root, *, owner=None, monitor=None):
        ensure((owner is None)!=(monitor is None),"choose one source")
        self.owner,self.monitor=owner,monitor
        self.root=root
        self.session=owner.session if owner else uuid.uuid4().hex
        self.seq=0
        self.start_ns=time.monotonic_ns()

    def handle(self, msg):
        ensure(type(msg) is dict, "JSON object required")
        op=msg.get("op")
        if op=="status" and set(msg)=={"op"}:
            state=self.owner.status() if self.owner else self.monitor.poll()
            return dict(mode="owner" if self.owner else "monitor", session=self.session,
                        elapsed_s=round((time.monotonic_ns()-self.start_ns)/1e9,3),
                        motor_api=False, state=state)
        ensure(self.owner is not None,"monitor is read only")
        ensure(msg.get("session")==self.session,"stale session")
        if op=="observe" and set(msg)=={"op","session"}:
            return self.owner.observe()
        ensure(op in ("start","finish") and set(msg)=={"op","session","take"},"unsupported operation")
        return getattr(self.owner,op)(msg["take"])

    def request(self, msg):
        self.seq+=1
        at=time.monotonic_ns()
        row=dict(session=self.session,seq=self.seq,wall=time.time(),begin_ns=at)
        try:
            row["op"]=str(msg.get("op"))[:24] if type(msg) is dict else "invalid"
            result=self.handle(msg)
            row["ok"]=True
            return dict(ok=True,result=result)
        except Exception as e:
            row.update(ok=False,error=str(e)[:300])
            return dict(ok=False,error=row["error"])
        finally:
            row["end_ns"]=time.monotonic_ns()
            with (self.root/"runtime.jsonl").open("a",encoding="utf8") as f:
                print(json.dumps(row),file=f)


class Handler(socketserver.StreamRequestHandler):
    def handle(self):
        self.connection.settimeout(4)
        try:
            data=self.rfile.readline(MAX_REQUEST+1)
            ensure(len(data)<=MAX_REQUEST and data.endswith(b"\n"),"invalid frame")
            reply=self.server.runtime.request(json.loads(data))
        except Exception as e: reply={"ok":False,"error":str(e)[:180]}
        try: self.wfile.write((json.dumps(reply,allow_nan=False)+"\n").encode())
        except OSError: pass


@contextmanager
def locked(root):
    import fcntl
    ensure(not root.is_symlink(), "unsafe runtime directory")
    root.mkdir(parents=True,exist_ok=True,mode=0o700)
    ensure(root.stat().st_uid==os.getuid() and not root.stat().st_mode&0o077,"private root required")
    with (root/"owner.lock").open("a") as f:
        fcntl.flock(f,fcntl.LOCK_EX|fcntl.LOCK_NB)
        yield


def serve(root, factory, lifetime=None):
    with locked(root):
        address=root/"sdk.sock"
        if address.is_socket(): address.unlink()
        runtime=factory()
        if runtime.owner is not None:
            ensure(lifetime is None,"no automatic exit of SDK owner")
        with socketserver.UnixStreamServer(str(address),Handler) as server:
            os.chmod(address,0o600)
            server.runtime=runtime
            server.timeout=.15
            until=None if lifetime is None else time.monotonic()+lifetime
            last_check=0.
            try:
                while until is None or time.monotonic()<until:
                    server.handle_request()
                    if time.monotonic()-last_check>=(1.0 if runtime.owner else .25):
                        if runtime.owner:
                            runtime.owner.status()
                        else:
                            runtime.monitor.poll()
                        last_check=time.monotonic()
            finally:
                address.unlink(missing_ok=True)


def request(root,msg):
    with socket.socket(socket.AF_UNIX,socket.SOCK_STREAM) as conn:
        conn.settimeout(15)
        conn.connect(str(root/"sdk.sock"))
        conn.sendall((json.dumps(msg)+"\n").encode())
        data=conn.makefile("rb").readline(65537)
        ensure(len(data)<=65536 and data.endswith(b"\n"),"invalid response")
        return json.loads(data)


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument('operation',choices=['monitor','owner','status','observe','start','finish'])
    parser.add_argument('params',nargs='*')
    args=parser.parse_args()
    op=args.operation
    params=args.params
    os.umask(0o077)
    if op=="monitor":
        ensure(len(params) in (1,2) and NAME.fullmatch(params[0]),"existing take name required")
        folder=BASE/params[0]
        ensure(folder.is_dir() and not folder.is_symlink(),"missing take")
        lifetime=int(params[1]) if len(params)==2 else None
        ensure(lifetime is None or 1<=lifetime<=3600,"invalid monitor duration")
        serve(ROOT,lambda:Runtime(ROOT,monitor=IndexMonitor(folder)),lifetime)
    elif op=="owner":
        ensure(not params,"unexpected arguments")
        serve(ROOT,lambda:Runtime(ROOT,owner=exclusive_start()))
    else:
        ensure(len(params)=={"status":0,"observe":1,"start":2,"finish":2}[op],"parameter count")
        msg=dict(op=op)
        if params:msg['session']=params[0]
        if len(params)>1:msg['take']=params[1]
        response=request(ROOT,msg)
        print(json.dumps(response))
        sys.exit(0 if response['ok'] else 1)
