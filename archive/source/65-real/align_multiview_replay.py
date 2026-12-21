"""Paired comparison against the frozen Align decisions. Only archived observations."""
import hashlib
import json
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np

from align import AlignWorker
from align_vision import image_measure, grasp_review, grasp_candidate
from align_multiview import recover
from replay_grasp import CASES
from robot import DIMS
from tower_cycle import TowerCycle
from tower_offline import task
from tower_perception import Wrist
from tower_support import decode_depth

ROOT = Path(__file__).resolve().parent
BASELINE = ROOT/"Align_离线验证.json"


def load_case(case):
    group, name, kind, sides, floor = case
    prefix = f"65_{group}_{name}"
    paths = {s: ROOT/(prefix+"_"+s+".jpg") for s in ("head","left","right")}
    paths.update(depth=ROOT/(prefix+"_depth.bin"), receipt=ROOT/(prefix+"_回执.json"))
    raw = {k:path.read_bytes() for k,path in paths.items()}
    receipt = json.loads(raw.pop("receipt"))
    if receipt["ok"] is not True:
        raise ValueError("no measured checkpoint")
    joints = receipt["joints"]
    if abs(joints["lift_joint"]-.5)>.004 or abs(joints["head_pitch_joint"]-.179474)>.003 or abs(joints["head_yaw_joint"])>.003:
        raise ValueError("working calibration mismatch")
    return prefix,kind,tuple(sides),floor+DIMS[kind][2],joints,raw,paths


def evaluate(case, worker, use_fusion):
    prefix,kind,sides,top,joints,raw,_ = case
    dims = DIMS[kind]
    start = perf_counter()
    jobs = {"depth":(decode_depth,(raw["depth"],))}
    for side in sides:
        jobs[side] = (image_measure,(raw[side],joints,side,top,kind))
    binding = dict(scene=prefix)
    results = worker.collect(worker.submit(binding,start,jobs),binding)
    depth = results.pop("depth")
    initial = grasp_review(results,dims)
    report = initial
    fusion = {}
    candidate = None
    decision = report["action"]
    if decision == "observe" and use_fusion:
        fusion = recover(results,raw,depth,joints,sides,top,kind,worker)
        if fusion.get("review",{}).get("action")=="align":
            report = fusion["review"]
            decision = report["action"]
    review_time = perf_counter()
    if decision == "align":
        q = [[joints[f"{s}_arm_joint{i}"] for i in range(1,7)] for s in ("left","right")]
        try:
            candidate = grasp_candidate(fusion.get("measurements",results),report,dims,q)
        except ValueError as exc:
            decision = "replan"
            report = dict(report,reason=str(exc))
    finish = perf_counter()
    return dict(name=prefix,kind=kind,sides=sides,initial=initial,review=report,
                action=decision,measurements=results,fusion=fusion,candidate=candidate), (
                (review_time-start)*1000,(finish-start)*1000)


def check_entry(case, record):
    """Exercise normal local_review without any motion, SDK or accepted collision checks."""
    name,kind,sides,top,joints,raw,_ = case
    skill = task()[2 if kind=="long" else int(sides==("right",))]
    context = dict(source="archive",session="replay",scene_id=name,skill_version="offline")
    part = dict(support_z=top-DIMS[kind][2],dims=DIMS[kind])
    cycle = TowerCycle(context,{skill.part:part})
    facts = dict(wrist_measurements=record["measurements"],side=sides[0],
                 align_frames=raw,align_joints=joints)
    try:
        outcome = cycle.local_review(skill,"approach",facts,decode_depth(raw["depth"]))
        if record["action"] == "align":
            assert outcome["reason"] == "clearance_unknown" and "proposal" not in outcome
        else:
            assert outcome["action"] == record["action"]
    finally:
        cycle.close()


def wrist_overlays(case,record):
    _,kind,sides,top,joints,raw,_ = case
    combined = record["fusion"].get("measurements",record["measurements"])
    marks = {}
    for side in sides:
        im = cv2.imdecode(np.frombuffer(raw[side],np.uint8),1)
        eye = Wrist((im,joints),side)
        center = eye.tcp[:2]
        box = np.array([[-.06,-.08],[.06,-.08],[.06,.08],[-.06,.08]])
        ring = np.vstack([np.linspace(a,b,12,endpoint=False) for a,b in zip(box,np.roll(box,-1,axis=0))])
        polygon = eye.project(center + ring[:,:1]*eye.right + ring[:,1:]*eye.down,top)
        m = combined[side]
        row = dict(polygon=polygon, tcp=eye.project(center[None],top)[0],cue=m.get("pixel_cue"))
        if m["action"] == "measured":
            row["goal"] = eye.project(np.array([m["target"]["center"][:2]]),top)[0]
            axis = np.array(m["target"]["axis"])
            tangent = np.array([-axis[1],axis[0]])
            row["axis"] = eye.project(m["target"]["center"][:2]+np.array([[-.025],[.025]])*tangent,top)
        marks[side] = row
    return marks


def stats(samples):
    data = np.asarray(samples)
    return dict(n=len(data),median_ms=np.median(data,0).round(2),
                p95_ms=np.percentile(data,95,axis=0).round(2))


def later_receipts(name, joints, hashes):
    # Inspect what actually happened only after all decisions have been computed.
    _, group, stage = name.split("_",2)
    path = ROOT/f"65_{group}_stages.jsonl"
    data = path.read_bytes()
    hashes[path.name] = hashlib.sha256(data).hexdigest()
    events = [r for r in map(json.loads,data.splitlines()) if r["event"]=="result"]
    index = next(i for i,r in enumerate(events) if r["id"]==stage)
    assert all(abs(events[index]["joints"][k]-v)<1e-5 for k,v in joints.items())
    return [dict(stage=r["id"],ok=r["ok"],error=r.get("error"),
                 delay_s=round(r["wall"]-events[index]["wall"],2))
            for r in events[index+1:index+4]]


def convert(value):
    if isinstance(value,np.ndarray):
        return value.tolist()
    return value.item()


def main():
    cv2.setNumThreads(1)
    frozen = json.loads(BASELINE.read_bytes())
    cases = [load_case(c) for c in CASES]
    records,hashes,times = {},{},{}
    worker = AlignWorker()
    try:
        for iteration in range(5):
            for idx,case in enumerate(cases):
                name = case[0]
                old = frozen["grasp"][name]["review"]["action"]
                for use in ([True,False] if (iteration+idx)%2 else [False,True]):
                    record, ms = evaluate(case,worker,use)
                    assert record["initial"]["action"] == old
                    if old!="observe":
                        assert old==record["action"]
                    if use:
                        if name in records:
                            assert records[name]["action"]==record["action"]
                        records[name]=record
                    if iteration:
                        key = ("observe" if old=="observe" else "other")+("_fusion" if use else "_original")
                        times.setdefault(key,[]).append(ms)
    finally:
        worker.close()
    for case in cases:
        name = case[0]
        record = records[name]
        check_entry(case,record)
        for path in case[-1].values():
            sha = hashlib.sha256(path.read_bytes()).hexdigest()
            hashes[path.name] = sha
            original = frozen["sha256"].get(str(path.relative_to(ROOT.parents[1])))
            if original:
                assert original == sha
        if record["initial"]["action"]!="observe":
            continue
        record["overlays"]=wrist_overlays(case,record)
        _,kind,sides,top,joints,raw,_ = case
        record["later"]=later_receipts(name,joints,hashes)
        record["sensitivity"] = {}
        for dz in (-3,3):
            shifted=(name,kind,sides,top+dz/1000,joints,raw,case[-1])
            extra = AlignWorker()
            try:
                changed,_=evaluate(shifted,extra,True)
                record["sensitivity"][str(dz)] = dict(action=changed["action"],review=changed["review"])
            finally:
                extra.close()
        print(name,record["action"],record["fusion"].get("reason"),
              [x["action"] for x in record["sensitivity"].values()])
    summary = dict(source="offline",records=records,timing={k:stats(v) for k,v in times.items()},
                   files=hashes,baseline_sha=hashlib.sha256(BASELINE.read_bytes()).hexdigest())
    print(summary["timing"])
    (ROOT/"Align_多视角回放.json").write_text(json.dumps(summary,ensure_ascii=False,
                    allow_nan=False,indent=2,default=convert),encoding="utf8")


if __name__=="__main__":
    main()
