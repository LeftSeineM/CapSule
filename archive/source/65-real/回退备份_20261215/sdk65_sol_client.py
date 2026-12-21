"""Same-host Sol/CaP client. Never creates an SDK client or a heartbeat.
Read calls, recording and reviewed-stage submission use a private Unix socket.
The skill planner supplies the independent evidence, not the language model.
"""
from pathlib import Path
import json
import uuid
import os
import time
import hashlib
from sdk65_runtime import ROOT,SERIAL,Fault,request,ensure,NAME
from sdk65_motion import check_shape,digest,canonical,REQUIRED


def _write_new(path,doc):
    data=canonical(doc)
    fd=os.open(path,os.O_CREAT|os.O_WRONLY|os.O_EXCL|os.O_NOFOLLOW,0o600)
    with os.fdopen(fd,'wb') as f:
        f.write(data)
        f.flush()
        os.fsync(f.fileno())


class SolClient:
    def __init__(self,root=ROOT):
        self.root=Path(root)
        state=self.status()
        ensure(state["mode"]=="owner" and state["state"]["serial"]==SERIAL
               and state.get('motor_api') is True,"unexpected service")
        self.session=state['session']
        self.generation=state['generation']

    def _call(self,op,**kw):
        packet={"op":op,**kw}
        if op!="status":packet["session"]=self.session
        answer=request(self.root,packet)
        ensure(answer["ok"],answer.get("error","no reply"))
        return answer["result"]

    def status(self):
        status=self._call("status")
        if hasattr(self,"session"):
            ensure(self.session==status['session'] and self.generation==status["generation"],"stale client")
        return status

    def catalog(self):return self._call("catalog")
    def read(self,method):return self._call("read",method=method)
    def observe(self):return self._call("observe")
    def rgbd(self):return self._call("rgbd")
    def ik(self,side,xyz,xyzw):return self._call("ik",side=side,xyz=list(xyz),xyzw=list(xyzw))
    def start(self,take):return self._call("start",take=take)
    def finish(self,take):return self._call("finish",take=take)
    def result(self,key):return self._call("result",id=key)
    def preflight(self,key):return self._call("preflight",id=key)
    def stop(self):return self._call("stop")
    def emergency_stop(self):return self._call("emergency_stop")
    def release_unarmed(self):return self._call("release")

    def prepare(self,command,*,source_positions,review):
        """review(plan) returns independent, contemporaneous collision/health records.
        The caller is the trusted host skill planner. On failure no command is submitted.
        source_positions are the planner's exact 17-axis measurement in service order.
        """
        status=self.status()
        ensure(status["state"]["recording_healthy"] and not status["motion_locked"],"recording or health")
        check_shape(command)
        key="stage-"+uuid.uuid4().hex
        issued=time.time()
        plan=dict(serial=SERIAL,session=self.session,generation=self.generation,
                  take=status["state"]["recording"],start=list(source_positions),issued=issued,
                  expires=issued+15.,command=command)
        fingerprint=digest(plan)
        evidence=review(json.loads(canonical(plan)))
        ensure(digest(plan)==fingerprint and evidence["plan_sha256"]==fingerprint,"plan not reviewed")
        ensure(REQUIRED<=set(evidence["checks"]) and all(v is True for v in evidence["checks"].values()),
               "review incomplete")
        ensure(issued<=evidence["wall"]<=time.time() and time.time()-evidence["wall"]<=3,
               "review out of date")
        for k in ("geometry","health","clearance","controller"):
            ensure(type(evidence[k]) is dict and evidence[k],"no "+k+" evidence")
        proof=dict(plan_sha256=fingerprint,evidence_sha256=digest(evidence),
                   wall=evidence["wall"],checks=evidence["checks"])
        for folder,data in [('plans',plan),('evidence',evidence),('reviews',proof)]:
            _write_new(self.root/folder/(key+".json"),data)
        receipt=self.preflight(key)
        ensure(receipt['sha256']==fingerprint,"unmatched server receipt")
        return receipt

    def run(self,receipt):
        """Call once. If disconnected reconnect and check result(receipt['id'])."""
        return self._call("run",id=receipt['id'],sha256=receipt['sha256'])

    def wait(self,key,timeout=30.):
        end=time.monotonic()+timeout
        while time.monotonic()<end:
            row=self.result(key)
            if row["outcome"]!="pending":return row
            time.sleep(.1)
        raise TimeoutError("outcome unknown; query result only: "+key)
