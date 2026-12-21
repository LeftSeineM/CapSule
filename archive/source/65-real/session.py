"""Host-side 250 Hz physics loop and separate, sensor-only client process."""
import json
import os
from pathlib import Path
import shutil
import subprocess
import sys
import time
import numpy as np
import torch
from PIL import Image
from rig import CFG


def put(path,data):
    tmp=path.with_suffix(".next")
    tmp.write_text(json.dumps(data))
    tmp.replace(path)


def operate(ctx,robot,cams,read,order,exposure,names,run):
    if os.getenv("TRIAL","").startswith("q4"):
        while not (run/"ready").is_file():
            time.sleep(.2)
    exchange=Path("/dev/shm")/("ex65_"+run.name)
    exchange.mkdir(exist_ok=False)
    code=Path(__file__).resolve().parent
    for filename in ("client.py","robot.py","vision.py","calibration.json","q4.py","evidence.py","servo.py","servo_intent.json"):
        if (code/filename).is_file():
            shutil.copy2(code/filename,exchange/filename)
    mode=os.getenv("TRIAL")
    output=(run/"client.log").open("w")
    client=subprocess.Popen([sys.executable,"-u","client.py",mode],cwd=exchange,
                            env={k:v for k,v in os.environ.items() if k in
                                 ("PATH","LANG","LD_LIBRARY_PATH","OMP_NUM_THREADS","OPENBLAS_NUM_THREADS","MODEL_SOCKET")},
                            stdout=output,stderr=subprocess.STDOUT)
    index=0
    active=None
    ack=0
    tick=0
    marks=[]
    q=robot.data.default_joint_pos.clone()
    readings=(run/"readings.jsonl").open("w")
    frames=(run/"frames.jsonl").open("w")
    lower,upper=CFG["limits"]
    last=read()[:,:6].copy()
    start=time.monotonic()
    next_frame=0.
    try:
        while client.poll() is None:
            sim=tick*.004
            if active is None and (exchange/"request.npz").exists():
                with np.load(exchange/"request.npz",allow_pickle=False) as data:
                    cmds=data["commands"]
                    phase=str(data["phase"])
                    request=int(data["sequence"])
                (exchange/"request.npz").unlink()
                if request!=ack+1 or cmds.ndim!=2 or cmds.shape[1]!=14 or not np.isfinite(cmds).all():
                    raise RuntimeError("bad request")
                qs=cmds[:,:12].reshape(-1,2,6)
                if (np.any(qs<lower) or np.any(qs>upper) or np.min(cmds[:,12:])<0 or np.max(cmds[:,12:])>.9
                    or np.max(np.abs(np.diff(qs,axis=0,prepend=last[None])))>.065):
                    raise RuntimeError("joint command bounds")
                active=tick
                marks.append([phase,sim,time.monotonic()-start,len(cmds)])
                print("command",marks[-1],flush=True)
            if active is not None:
                offset=(tick-active)//5
                if offset==len(cmds):
                    active=None
                    ack=request
                elif (tick-active)%5==0:
                    last=qs[offset]
                    g=cmds[offset,12:]/2-.065
                    values=np.column_stack([last,g,-g]).ravel()
                    q[0,order]=torch.tensor(values,dtype=q.dtype)
                    robot.set_joint_position_target(q)
                    robot.write_data_to_sim()
            ctx.step(render=False)
            robot.update(.004)
            tick+=1
            sim=tick*.004
            if tick%10==0:
                joints=read()
                print(json.dumps([sim,time.monotonic()-start,ack,joints.round(5).tolist()]),file=readings)
            if sim>=next_frame and (sim>=time.monotonic()-start-.01 or sim-next_frame>1.2):
                joints=read()
                data=exposure(ctx,cams,joints,1)
                stamp=time.monotonic()-start
                tmp=exchange/"pending.npz"
                np.savez(tmp,**data,stamp=sim,published=stamp,completed=ack,seq=index)
                tmp.replace(exchange/"sensor.npz")
                pic=Image.fromarray(np.hstack([data[k] for k in ("head","left","right")]))
                pic.save(run/f"{index:06d}.jpg",quality=91)
                print(json.dumps([index,sim,stamp,ack]),file=frames,flush=True)
                index+=1
                next_frame=sim+.24
            delay=sim-(time.monotonic()-start)
            if delay>0:
                time.sleep(delay)
        if client.returncode:
            raise RuntimeError("sensor client failed")
    finally:
        wall=time.monotonic()-start
        if client.poll() is None:
            client.terminate()
            client.wait()
        output.close()
        readings.close()
        frames.close()
        for name in ("report.json","events.jsonl"):
            if (exchange/name).exists():
                shutil.copyfile(exchange/name,run/name)
        for f in exchange.glob("obs_*.npz"):
            shutil.copyfile(f,run/f.name)
        put(run/"timing.json",dict(start=start,wall=wall,physics=tick*.004,rtf=tick*.004/wall,
                                   commands=marks,frames=index))
        shutil.rmtree(exchange)
