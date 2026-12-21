"""Sol client and private EX001 session manager. Importing this module opens no SDK connection."""
import argparse
import sys
from concurrent.futures import ThreadPoolExecutor
from dataclasses import asdict,is_dataclass
import hashlib
import inspect
import json
import math
import os
from pathlib import Path
import socket
import socketserver
from threading import Event, Lock, Thread
import time
import uuid

from sdk65_runtime import (ROOT, SERIAL, NAME, Handler, Runtime, ensure, exclusive_start,
                           locked, request)
from sdk65_motion import Motion, METHODS, DIGEST, digest, state, match, private_json

HERE=Path(__file__).resolve().parent
MANIFEST=json.loads((HERE/'control_vendor_manifest.json').read_bytes())
SPECIAL={"robot_control.emergency_stop":"emergency_stop","state.heart_beat":"session_owned",
         "robot_control.recover_emergency_stop":"onsite_recovery"}
CAMERA={"head":"head_camera.get_rgb_image","depth":"head_camera.get_depth_image",
        "left":"left_arm_camera.get_raw_image","right":"right_arm_camera.get_raw_image"}
KNOWN_TIMEOUT={k+".get_motor_status" for k in ("left_arm","right_arm","left_gripper","right_gripper","lift")}
OPS=("catalog","status","observe","read","rgbd","ik","start","finish","preflight","run","result",
     "stop","emergency_stop","release")


def route(key):
    if key in SPECIAL:return SPECIAL[key]
    if key in METHODS:return "reviewed_"+METHODS[key]
    service,name=key.split(".")
    if name.startswith("get_") and service not in ("audio","benchmark") or key in ("tf.subscribe_tf","tf.subscribe_tf_static"):
        return "read"
    if service in ("chassis","master_left_arm","master_right_arm","navigation"):
        return "outside_fixed_station"
    return "not_bound"


def catalog(client=None):
    out={}
    for device,record in MANIFEST["services"].items():
        target=getattr(client,device,None) if client is not None else None
        methods={m["name"]:m["signature"] for m in record["methods"]}
        if target is not None:
            methods={n:str(inspect.signature(f)) for n,f in inspect.getmembers(type(target),inspect.isfunction)
                     if not n.startswith("_")}
        for name,signature in methods.items():
            key=device+"."+name
            bound=target is not None and callable(getattr(target,name,None))
            item={"signature":signature,"route":route(key) if client is None or bound else "not_installed",
                  "prior_timeout":key in KNOWN_TIMEOUT}
            out[key]=item
    return out


def pack(value):
    if hasattr(value,"to_dict"):return value.to_dict()
    if is_dataclass(value):return asdict(value)
    if hasattr(value,"name"):return value.name
    return value


def store_blob(root,data,suffix):
    path=root/"captures"/(uuid.uuid4().hex+suffix)
    with path.open('xb') as f:f.write(data)
    return dict(path=str(path),sha256=hashlib.sha256(data).hexdigest(),bytes=len(data))


STREAM_CAMERA = {
    'head': 'head_camera.get_rgb_video_stream',
    'depth': 'head_camera.get_depth_video_stream',
    'left': 'left_arm_camera.get_video_stream',
    'right': 'right_arm_camera.get_video_stream',
}


def synchronized_streams(control):
    """Pair original exposures, refreshing only the lagging streams."""
    from contextlib import ExitStack
    deadline = time.monotonic() + 1.4
    latest = {}
    stamps = {}
    with ExitStack() as stack, ThreadPoolExecutor(max_workers=4) as pool:
        streams = {}
        for key, method in STREAM_CAMERA.items():
            service, name = method.split('.')
            stream = getattr(getattr(control.owner.client, service), name)(timeout=1.5)
            stack.callback(stream.close)
            streams[key] = stream
        pending = set(streams)
        while time.monotonic() < deadline:
            futures = {k: pool.submit(next, streams[k]) for k in pending}
            for key, future in futures.items():
                frame = future.result(timeout=max(.001, deadline-time.monotonic()))
                ts = frame.header.stamp
                ensure(0 <= ts.nanosec < 10**9, 'invalid exposure time')
                stamp = ts.sec + ts.nanosec*1e-9
                ensure(stamps.get(key, 0) < stamp <= time.time(), 'camera clock regression')
                stamps[key] = stamp
                latest[key] = frame
            cutoff = max(max(stamps.values())-.10, time.time()-.30)
            pending = {k for k, t in stamps.items() if t < cutoff}
            if not pending:
                return {k: camera_payload(frame, STREAM_CAMERA[k], control.root, time.time())
                        for k, frame in latest.items()}
    raise ValueError('unsynchronized RGB-D')


def read_one(client,key,root,registry):
    ensure(key in registry and registry[key]["route"]=="read","not an installed read API")
    service,name=key.split(".")
    fn=getattr(getattr(client,service),name)
    reply=fn(timeout=1.5)
    if name.endswith("_stream") or name.startswith("subscribe_"):
        try: reply_value=next(reply)
        finally: reply.close()
        reply=reply_value
    received=time.time()
    if service.endswith("_camera"):
        return camera_payload(reply,name,root,received)
    try:encoded=json.dumps(pack(reply),allow_nan=False,ensure_ascii=False).encode()
    except (TypeError,ValueError):
        return dict(received=received,encoding="protobuf",**store_blob(root,bytes(reply),'.pb'))
    if len(encoded)>32000:
        return dict(received=received,encoding="json",**store_blob(root,encoded,'.json'))
    return dict(received=received,data=json.loads(encoded))


def camera_payload(reply,name,root,received):
        stamp=reply.header.stamp
        source=stamp.sec+stamp.nanosec*1e-9
        ensure(0<=received-source<=.30,"old camera frame")
        data=bytes(reply.data)
        depth="depth" in name
        if depth:
            raw=data.find(b"\x89PNG\r\n\x1a\n")
            ensure(raw>=0 and data[raw+24:raw+26]==b"\x10\x00","expected 16-bit depth PNG")
        else:
            ensure(data.startswith(b'\xff\xd8') and data.rstrip(b'\0').endswith(b'\xff\xd9'),"bad JPEG")
        result=store_blob(root,data,'.bin' if depth else '.jpg')
        result.update(stamp=source,received=received,frame=reply.header.frame_id,
                      format=getattr(reply,"format",""),payload_start=raw if depth else 0)
        return result


def valid_id(v):
    ensure(type(v) is str and NAME.fullmatch(v),"invalid ID")
    return v


def _private_folder(path):
    ensure(path.is_dir() and not path.is_symlink() and path.stat().st_uid==os.getuid()
           and path.stat().st_mode&0o077==0,"nonprivate runtime path")


class Control(Runtime):
    """Serialized local calls, with a single worker for one non-queued stage."""
    def __init__(self,root,owner):
        super().__init__(root,owner=owner)
        for name in ("captures","plans","reviews","evidence","results"):
            path=root/name
            path.mkdir(mode=0o700,exist_ok=True)
            _private_folder(path)
        self.registry=catalog(owner.client)
        self.verified={}
        self.release_requested=False
        self.stop_event=Event()
        self.busy=None
        self.loglock=Lock()
        self.motion=Motion(owner,root,self.journal,self.stop_event)
        self.stop_attempted=False

    def journal(self,event,**fields):
        with self.loglock:
            record=dict(session=self.session,wall=time.time(),mono_ns=time.monotonic_ns(),
                        request_id=self.busy,event=event,**fields)
            with (self.root/"control.jsonl").open("a") as f:
                print(json.dumps(record,allow_nan=False),file=f,flush=True)

    def result_path(self,key):
        return self.root/"results"/(valid_id(key)+".json")

    def save(self,key,row,first=False):
        dst=self.result_path(key)
        temp=dst if first else dst.with_suffix(".pending")
        with temp.open('x') as f:
            json.dump(dict(id=key,session=self.session,wall=time.time(),**row),f,allow_nan=False)
            f.flush()
            os.fsync(f.fileno())
        if not first:os.replace(temp,dst)

    def worker(self,key,signature):
        try:
            result=self.motion.execute(key,signature)
            row=dict(outcome="verified",result=result)
        except BaseException as exc:
            self.owner.invalidate(str(exc))
            row=dict(outcome="blocked_or_uncertain",reason=str(exc)[:400])
        try:
            self.save(key,row)
            self.journal("finished",**row)
        except Exception as exc:
            self.owner.invalidate("uncertain result: "+str(exc))
        finally:self.busy=None

    def read(self,key):
        t=time.monotonic()
        try:
            data=read_one(self.owner.client,key,self.root,self.registry)
        except Exception as exc:
            code=getattr(exc,'code',lambda:None)()
            self.verified[key]={"last":"error","code":str(code),"wall":time.time()}
            raise
        self.verified[key]={"last":"reply","elapsed_ms":round(1000*(time.monotonic()-t),2),
                            "wall":time.time()}
        return data

    def handle(self,msg):
        ensure(type(msg) is dict,"object expected")
        op=msg.get("op")
        if op=="status":
            ensure(set(msg)=={"op"},"extra fields")
            status=self.owner.status() if not self.busy else dict(session=self.session,serial=SERIAL,
                fault=self.owner.fault,recording=self.owner.take.root.name if self.owner.take else None)
            status["stage_bound"]=bool(self.motion.activation and not self.owner.fault)
            return dict(mode="owner",session=self.session,state=status,elapsed_s=(time.monotonic_ns()-self.start_ns)/1e9,
                        motor_api=True,active_request=self.busy,requested_work=self.motion.work,
                        motion_locked=bool(self.owner.fault or self.stop_event.is_set()),generation=list(self.owner.expected))
        ensure(msg.get('session')==self.session,'foreign or expired session')
        fields=set(msg)-{'op','session'}
        if op=="catalog":
            ensure(not fields,"extra fields")
            return dict(ops=OPS,model=MANIFEST['model'],version=MANIFEST["installed_sdk_version"],
                        methods=self.registry,observed=self.verified,profile="fixed-base",
                        action_policy="reviewed stages only; no raw writes or automatic recovery")
        if op=="result":
            ensure(fields=={'id'},"expected id")
            file=self.result_path(msg["id"])
            ensure(file.is_file() and not file.is_symlink(),"unknown request")
            row=json.loads(file.read_bytes())
            ensure(row["session"]==self.session,"previous session result is archival only")
            return row
        if op in ('stop','emergency_stop'):
            ensure(not fields,"extra fields")
            self.stop_event.set()
            self.owner.invalidate("operator requested "+op)
            if op=="stop":
                self.journal("submission_locked")
                return {"blocked_further_submissions":True,"physical_stop_verified":False}
            ensure(not self.stop_attempted,"emergency request already attempted; use physical emergency control")
            self.stop_attempted=True
            ensure(self.owner.client.system.get_static_info(timeout=.6).device_sn==SERIAL,"identity changed")
            answer=self.owner.client.robot_control.emergency_stop(timeout=1)
            self.journal("emergency_stop_reply",accepted=answer.is_success)
            return dict(accepted=answer.is_success,physical_stop_verified=False)
        ensure(not self.busy,"stage in progress, inspect result")
        if op=="release":
            ensure(not fields and not self.motion.used and self.owner.take is None
                   and self.owner.controller is None and not self.owner.fault,"not an idle never-armed session")
            self.owner.checked()
            ensure(self.owner.observe()["sdk_reported_mode"]=="UNSET","SDK mode set")
            self.release_requested=True
            self.journal("passive_client_exit")
            return {"exiting":True}
        if op in ('start','finish','observe'):
            if op=="finish" and self.motion.used:
                ensure(not self.owner.fault and not self.stop_event.is_set(),"uncertain motion; keep recording")
                self.owner.checked()
                match(state(self.owner.client),state(self.owner.client))
            return super().handle(msg)
        if op=="ik":
            ensure(fields=={"side","xyz","xyzw"} and msg["side"] in ("left","right"),"IK request fields")
            from sdk65_motion import vector
            import numpy as np
            from scipy.spatial.transform import Rotation
            from robot import solve
            ensure(vector(msg["xyz"],3) and vector(msg["xyzw"],4) and
                   abs(np.linalg.norm(msg["xyzw"])-1)<.001,"invalid pose")
            q=state(self.owner.client)
            ensure(abs(q[14]-.50)<.002,"IK model calibrated at 0.50 m only")
            side=int(msg["side"]=="right")
            result=solve(side,np.array(msg["xyz"]),Rotation.from_quat(msg["xyzw"]).as_matrix(),
                         np.array(q[6*side:6*side+6]))
            return dict(candidate_rad=result.tolist(),collision_checked=False,dispatched=False)
        if op=="read":
            ensure(fields=={"method"},"expected method")
            self.owner.checked()
            return self.read(msg["method"])
        if op=="rgbd":
            ensure(not fields,"extra fields")
            self.owner.checked()
            if all(self.registry.get(method,{}).get('route')=='read' for method in STREAM_CAMERA.values()):
                frames=synchronized_streams(self)
            else:
                with ThreadPoolExecutor(max_workers=4) as pool:
                    jobs={key:pool.submit(self.read,method) for key,method in CAMERA.items()}
                    frames={key:job.result() for key,job in jobs.items()}
            ts=[v["stamp"] for v in frames.values()]
            ensure(max(ts)-min(ts)<=.10 and time.time()-min(ts)<=.30,"unsynchronized RGB-D")
            frames["skew_s"]=max(ts)-min(ts)
            return frames
        if op in ("preflight","run"):
            ensure(fields==({"id"} if op=="preflight" else {"id","sha256"}),"invalid fields")
            key=valid_id(msg["id"])
            ensure(not self.result_path(key).exists(),"already submitted; query result")
            plan,proof=self.motion.inspect(key)
            signature=digest(plan)
            if op=="preflight":
                return dict(id=key,kind=plan["command"]["kind"],sha256=signature,expires=plan["expires"])
            ensure(msg["sha256"]==signature,"digest mismatch")
            self.save(key,dict(outcome="pending",sha256=signature),first=True)
            self.busy=key
            self.journal("accepted",sha256=signature)
            Thread(target=self.worker,args=(key,signature),daemon=False).start()
            return dict(id=key,accepted=True,verified=False)
        raise ValueError("unsupported operation")


def serve_control(root=ROOT,factory=exclusive_start):
    with locked(root):
        address=root/"sdk.sock"
        if address.is_socket():address.unlink()
        with socketserver.UnixStreamServer(str(address),Handler) as server:
            os.chmod(address,0o600)
            runtime=Control(root,factory())
            server.runtime=runtime
            server.timeout=.20
            last=time.monotonic()
            try:
                while not runtime.release_requested:
                    server.handle_request()
                    if time.monotonic()-last>=1 and not runtime.busy:
                        runtime.owner.status()
                        last=time.monotonic()
            finally:address.unlink(missing_ok=True)


def call(op,*args,root=ROOT,session=None):
    if op=="status":
        ensure(not args,"no status arguments")
        return request(root,dict(op=op))
    if session is None:session= request(root,{"op":"status"})["result"]["session"]
    if op=="ik":
        ensure(len(args)==8,"ik SIDE X Y Z QX QY QZ QW")
        return request(root,dict(op=op,session=session,side=args[0],xyz=list(map(float,args[1:4])),
                                 xyzw=list(map(float,args[4:]))))
    names={"read":["method"],"start":["take"],"finish":["take"],"result":["id"],
           "preflight":["id"],"run":["id","sha256"]}.get(op,[])
    ensure(len(names)==len(args),"incorrect arguments")
    return request(root,dict(op=op,session=session,**dict(zip(names,args))))


if __name__=="__main__":
    parser=argparse.ArgumentParser()
    parser.add_argument("op",choices=["serve",*OPS])
    parser.add_argument("params",nargs="*")
    parser.add_argument("--session")
    ns=parser.parse_args()
    os.umask(0o077)
    if ns.op=="serve":
        ensure(not ns.params and not ns.session,"unexpected arguments")
        serve_control()
    else:
        response=call(ns.op,*ns.params,session=ns.session)
        print(json.dumps(response,ensure_ascii=False))
        sys.exit(0 if response.get("ok") else 1)
