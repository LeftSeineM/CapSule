"""Replay archived pre-close wrists. Outcome receipts are joined only after scoring."""
from collections import Counter
from hashlib import sha256
import json
from pathlib import Path
from time import perf_counter_ns

import cv2
import numpy as np

from align_contact import capture_screen
from align_multiview_replay import load_case
from align_replay import OLD, VIDEO
from align_vision import image_measure
from replay_grasp import CASES, ROOT
from robot import DIMS
from tower_cycle import TowerCycle
from tower_offline import task

FILES = {}


def read(path):
    data = path.read_bytes()
    FILES[str(path.relative_to(ROOT.parents[1]))] = sha256(data).hexdigest()
    return data


def previous():
    for group, name, kind, sides in VIDEO:
        if kind == "roof":
            continue
        log = read(OLD / (group+"_stages.jsonl"))
        pose = next(x["joints"] for x in map(json.loads,log.splitlines())
                    if x["event"]=="capture" and x["name"]==name)
        prefix = ("" if group=="tower" else group+"_")+name
        paths = {s:OLD/(prefix+"_"+s+".jpg") for s in sides}
        yield prefix,kind,.753+DIMS[kind][2],pose,{s:p for s,p in paths.items() if p.exists()}


def original():
    for case in CASES:
        name,kind,sides,top,pose,_,paths = load_case(case)
        read(paths["receipt"])
        yield name,kind,top,pose,{s:paths[s] for s in sides}


def check_veto(name,kind,measurements):
    # The review must reach the real task gate even if the original alignment
    # would have stopped earlier. The archive context has no robot connection.
    skill = task()[2 if kind=="long" else 5]
    context = dict(source="archive",scene_id=name,session="offline",skill_version="test")
    cycle = TowerCycle(context,{})
    try:
        result = cycle.local_review(skill,"align",dict(wrist_measurements=measurements),None)
        assert result["action"]=="replan" and result["reason"]=="insufficient_capture"
        assert set(result["contact"]["adjust"])=={s for s,m in measurements.items()
                                                if m["contact"]["status"]=="adjust"}
    finally:
        cycle.close()


def score(episodes, group):
    records, timings = [], []
    for name,kind,top,pose,paths in episodes:
        measurements = {}
        for side,path in paths.items():
            data = read(path)
            image = cv2.imdecode(np.frombuffer(data,np.uint8),1)
            measurement = image_measure(data,pose,side,top,kind)
            measurements[side] = measurement
            cue = measurement["pixel_cue"]
            report = measurement["contact"]
            for _ in range(10):
                start = perf_counter_ns()
                current = capture_screen(image,pose,side,DIMS[kind],cue)
                timings.append((perf_counter_ns()-start)/1e6)
                assert current == report
            perturbations = {}
            if cue:
                for dy in (-4,4):
                    changed = dict(cue,jaws=[*cue["jaws"][:2],cue["jaws"][2]+dy])
                    test = capture_screen(image,pose,side,DIMS[kind],changed)
                    perturbations[str(dy)] = test["status"]
            records.append(dict(name=name,group=group,side=side,kind=kind,
                                image=str(path.relative_to(ROOT.parents[1])),cue=cue,
                                report=report,perturbations=perturbations))
        if any(m["contact"]["status"]=="adjust" for m in measurements.values()):
            check_veto(name,kind,measurements)
    return records,timings


def followup():
    before,after = [list(map(json.loads,read(ROOT/f"65_{name}_stages.jsonl").splitlines()))
                    for name in ("搭塔准备","搭塔准备同步续跑")]
    stop = next(x for x in before if x["event"]=="capture" and x["name"]=="prepfault")
    start = next(x for x in after if x["event"]=="capture" and x["name"]=="start")
    right = [f"right_arm_joint{k}" for k in range(1,7)]
    return dict(gap_s=start["wall"]-stop["wall"],
                right_grips=[x["g"][1] for x in (stop,start)],
                max_right_drift_rad=max(abs(start["joints"][k]-stop["joints"][k]) for k in right),
                continuation={x["id"]:x["ok"] for x in after if x["event"]=="result"
                              and x["id"] in ("synclift","synctransfer","syncseat","syncrelease")})


def main():
    cv2.setNumThreads(1)
    dev,t1=score(original(),"12/14")
    extra,t2=score(previous(),"12/13")
    rows=dev+extra
    for key,batch in (("main",dev),("additional",extra)):
        print(key, len(set(r["name"] for r in batch)), Counter(r["report"]["status"] for r in batch))
    print("alerts",[(r["name"],r["side"]) for r in rows if r["report"]["status"]=="adjust"])
    print("sensitivity",[(r["name"],r["side"]) for r in rows
                         if any(x!=r["report"]["status"] for x in r["perturbations"].values())])
    timing=dict(n=len(t1+t2),p50_ms=float(np.median(t1+t2)),p95_ms=float(np.percentile(t1+t2,95)))
    history=followup()
    print(timing,history)
    result = dict(source="archived_stills_only",samples=rows,timing=timing,
                  later_D=history,sha256=FILES)
    (ROOT/"Align_夹持复核.json").write_text(json.dumps(result,ensure_ascii=False,indent=2,
                            allow_nan=False,default=lambda x:x.tolist()),encoding="utf8")


if __name__=="__main__":
    main()
