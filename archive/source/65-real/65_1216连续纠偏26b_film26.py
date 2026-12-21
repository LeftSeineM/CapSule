"""On the robot. SDK readback and three native camera streams, no motion interface."""
import threading
import shutil
import time, hashlib, json
from pathlib import Path

def check_space(root, reserve_gib=1):
    if shutil.disk_usage(root).free < reserve_gib*1024**3:
        raise RuntimeError('insufficient recording space')

class Film:
    def __init__(self, client, sid):
        self.sid=sid
        self.root=Path.home()/"cap_runs"/("prove-"+sid)
        if shutil.disk_usage(self.root.parent).free < 3*1024**3:
            raise ValueError("insufficient recording space")
        self.root.mkdir(mode=0o700)
        self.started=time.time()
        self.stop=threading.Event()
        self.count={k:0 for k in ("head","left","right")}
        self.errors={}
        self.last={}
        self.threads=[]
        self.streams={}
        self.diag={}
        self.files={}
        for k,fn in zip(self.count,(client.head_camera.get_rgb_video_stream,client.left_arm_camera.get_video_stream,client.right_arm_camera.get_video_stream)):
            t=threading.Thread(target=self.record,args=(k,fn),daemon=True)
            t.start()
            self.threads.append(t)
        import shlex,importlib.metadata
        self.diag['sdk_version']=importlib.metadata.version('x2robot')
        self.diag['methods']=[k for k in dir(client.left_arm) if k.startswith('get_')]
        self.diag['health_methods']=[k for k in dir(client) if any(w in k for w in ('health','status','diagnos','state'))]
        self.diag['rpc_times']={}
        for name, fn in (("head",client.head.get_motor_status),("dynamic",client.system.get_dynamic_info),("mode",client.robot_control.get_manipulator_control_mode),
                         ("left",lambda timeout:client.left_arm.get_motor_status(timeout=timeout)),("right",lambda timeout:client.right_arm.get_motor_status(timeout=timeout))):
            try:
                self.diag["rpc_times"][name]=[time.time()]
                self.diag[name]=str(fn(timeout=2))[:2000]
            except Exception as e:
                self.diag[name+"_error"]=str(e)[:300]
            finally:
                self.diag['rpc_times'][name].append(time.time())
        for side,arm in (("left",client.left_arm),("right",client.right_arm)):
            try:self.diag[side+"_wrench"]=str(arm.get_wrench_ext_world(timeout=1))[:1000]
            except Exception as e:self.diag[side+"_wrench_error"]=str(e)[:200]
        for name in ("sdk65_lean.py","tower_cycle.py","tower_station.py","align_vision.py"):
            for p in self.root.parent.glob("**/"+name):
                if not p.is_symlink() and p.is_file() and p.stat().st_size<500000:
                    self.files[str(p)]=hashlib.sha256(p.read_bytes()).hexdigest()
        msg=client.state.get_all_joint_states(timeout=2)
        self.diag["joint_fields"]={x:len(getattr(msg,x,[])) for x in ("position","effort","velocity")}
        self.diag["client_cleanup"]=[name for name in ("close","disconnect") if callable(getattr(client,name,None))]
        self.diag["effort_names"]=list(msg.name)
        self.diag["samples"]=[]
        for n in range(24):
            msg=client.state.get_all_joint_states(timeout=1)
            if list(msg.name)!=self.diag["effort_names"]:
                raise RuntimeError("joint order")
            self.diag["samples"].append([time.time(),list(msg.effort)])
            time.sleep(.02)
    def record(self,k,fn):
        try:
            stream=fn()
            self.streams[k]=stream
            with (self.root/(k+".mjpg")).open("xb") as raw, (self.root/(k+".jsonl")).open("x") as index:
                for msg in stream:
                    wall=time.time()
                    if self.stop.is_set(): break
                    if self.count[k]%15==0:check_space(self.root)
                    data=bytes(msg.data)
                    if not data.startswith(b"\xff\xd8") or not data.rstrip(b"\0").endswith(b"\xff\xd9"):
                        raise ValueError("bad JPEG")
                    stamp=msg.header.stamp
                    row=[self.count[k],wall,stamp.sec+stamp.nanosec*1e-9,raw.tell(),len(data)]
                    raw.write(data)
                    index.write(json.dumps(row)+"\n")
                    self.count[k]+=1
                    self.last[k]=wall
                if not self.stop.is_set():raise RuntimeError('camera stream ended')
        except Exception as e:
            if not self.stop.is_set(): self.errors[k]=str(e)
        finally:
            if k in self.streams: self.streams[k].close()
    def status(self):
        return dict(healthy=not self.errors and all(time.time()-self.last.get(k,0)<0.5 for k in self.count),
                    started=self.started,root=str(self.root),frames=dict(self.count),errors=dict(self.errors),
                    diagnostics=self.diag,deployed=self.files)
    def finish(self):
        self.stop.set()
        for t in self.threads: t.join(1.5)
        hashes={}
        for f in sorted(self.root.iterdir()):
            h=hashlib.sha256()
            with f.open("rb") as raw:
                for b in iter(lambda:raw.read(1048576),b""): h.update(b)
            hashes[f.name]=h.hexdigest()
        report=dict(session=self.sid,serial=serial,started=self.started,last=self.last,frames=self.count,
                    errors=self.errors,stopped=all(not t.is_alive() for t in self.threads),sha256=hashes)
        (self.root/"report.json").write_text(json.dumps(report,indent=2))
        return report
