"""Offline EX001 Align replay. The timeline locates frames; no outcome labels enter Align."""
from collections import Counter
from hashlib import sha256
import hashlib
from time import perf_counter
import json

import cv2
import numpy as np

from align import AlignWorker
from align_vision import (grasp_image, grasp_review, image_measure, seat_offset,
                          grasp_candidate, place_review, measured_top)
from tower_offline import task, relative_goal
from tower_signals import parts_at
from replay_grasp import CASES
from robot import DIMS
from tower_perception import Wrist, in_hand, surface_from_depth, compare
from tower_study import samples, ROOT
from tower_support import board_surface, decode_depth, servo_candidate
from tower_support_replay import checker, trial_supports, prior_supports, OLD, PREFIX

VIDEO = [
    ("tower","dcontact","post",["left"]),
    ("cont","dcontact","post",["right"]),
    ("board3","bcontact","long",["left","right"]),
    ("board3","frightseat","long",["left","right"]),
    ("board3","oleftcontact","post",["left"]),
    ("board3","pcenterleft","post",["left"]),
    ("board3","yrightcontact","post",["right"]),
    ("board3","zarightcenter","post",["right"]),
    ("bsync","sbsettle","short",["left","right"]),
    ("bs2","ticapcontact","cap",["right"]),
    ("bs2","ufroofalignendfaces","roof",["right"]),
]
MOVIE = ROOT/"65号真机搭塔_整塔三视角展示.mp4"
SOURCES = {}


def read(path):
    data = path.read_bytes()
    SOURCES[str(path.relative_to(ROOT.parents[1]))] = sha256(data).hexdigest()
    return data


def video_replay():
    timeline = json.loads(read(ROOT/"65_整塔视频时间轴.json"))
    with MOVIE.open("rb") as stream:
        SOURCES[MOVIE.name] = hashlib.file_digest(stream,"sha256").hexdigest()
    video = cv2.VideoCapture(str(MOVIE))
    if not video.isOpened() or [int(video.get(i)) for i in (3,4,5,7)] != [1440,640,15,timeline["frames"]]:
        raise RuntimeError("video layout or timeline mismatch")
    rows = []
    try:
        for group,name,kind,sides in VIDEO:
            log = read(OLD/(group+"_stages.jsonl"))
            capture = next(r for r in map(json.loads,log.splitlines())
                           if r["event"]=="capture" and r["name"]==name)
            # Only examine the static dwell following a measured checkpoint. Never
            # transplant a pose onto moving frames. Sample using original wall time.
            stamp = capture["wall"]
            window = []
            for seg in timeline["segments"]:
                if seg["source"] is None or seg["kind"]=="execute":
                    continue
                if timeline["sources"][seg["source"]]["take"] != {
                    "tower":"tower","cont":"tower-continue","board3":"board-clearance",
                    "bsync":"paired-feedback","bs2":"paired-continuation"}[group]:
                    continue
                for j in range(seg["n"]):
                    wall = seg["start"] + (seg["end"]-seg["start"])*j/seg["n"]
                    if .05 <= wall-stamp <= 5:
                        window.append((seg["at"]+j,wall-stamp))
            if not window:
                raise ValueError("no static interval: "+name)
            video.set(cv2.CAP_PROP_POS_FRAMES,window[0][0])
            for index,dt in window:
                if int(video.get(cv2.CAP_PROP_POS_FRAMES)) != index:
                    video.set(cv2.CAP_PROP_POS_FRAMES,index)
                ok, frame = video.read()
                if not ok:
                    raise ValueError("missing video frame")
                inputs = {}
                for side in sides:
                    # Original camera rectangle in the three-view edited movie.
                    x = 494 if side=="left" else 957
                    raw = cv2.resize(frame[108:447,x:x+452],(640,480))
                    inputs[side] = grasp_image(raw,capture["joints"],side,.753+DIMS[kind][2],kind)
                result = grasp_review(inputs,DIMS[kind])
                rows.append(dict(stage=group+"_"+name,kind=kind,frame=index,display_s=index/15,
                                 after_capture_s=dt,inputs=inputs,decision=result["action"]))
    finally:
        video.release()
    return rows


def original_cases():
    cases = []
    for group,name,kind,sides,floor in CASES:
        prefix = "65_"+group+"_"+name
        pose = json.loads(read(ROOT/(prefix+"_回执.json")))["joints"]
        jobs = {}
        for side in sides:
            raw = read(ROOT/(prefix+"_"+side+".jpg"))
            jobs[side] = (image_measure,(raw,pose,side,floor+DIMS[kind][2],kind))
        cases.append((prefix,kind,jobs))
    return cases


def observed_corrections():
    rows = {}
    for before, after, side, kind in (("bcontact","frightseat","right","long"),
                                     ("oleftcontact","pcenterleft","left","post"),
                                     ("yrightcontact","zarightcenter","right","post")):
        for name in (before,after):
            key = "board3_"+name
            capture = next(r for r in map(json.loads, read(OLD/"board3_stages.jsonl").splitlines())
                           if r["event"]=="capture" and r["name"]==name)
            image = read(OLD/(key+"_"+side+".jpg"))
            measurement = image_measure(image,capture["joints"],side,.753+DIMS[kind][2],kind)
            rows[key] = measurement["pixel_cue"]
    return rows


def proposals(cases):
    values = {}
    for name,kind,jobs in cases:
        measured = {s:fn(*args) for s,(fn,args) in jobs.items()}
        result = grasp_review(measured,DIMS[kind])
        if result["action"] != "align":
            continue
        joints = next(iter(jobs.values()))[1][1]
        q = [[joints[f"{s}_arm_joint{i}"] for i in range(1,7)] for s in ("left","right")]
        try:
            values[name] = grasp_candidate(measured,result,DIMS[kind],q)
        except ValueError as error:
            values[name] = dict(error=str(error))
    return values


def stats(values):
    return dict(count=len(values),p50_ms=round(float(np.median(values)),3),
                p95_ms=round(float(np.percentile(values,95)),3),total_ms=round(sum(values),2))


def wrists(cases):
    worker = AlignWorker()
    costs = {}
    records = {}
    try:
        for i in range(5):
            for name,kind,jobs in cases:
                for mode in (("async","serial") if i%2 else ("serial","async")):
                    start = perf_counter()
                    if mode=="async":
                        ticket = worker.submit(dict(stage=name),i,jobs)
                        measured = worker.collect(ticket,dict(stage=name))
                    else:
                        measured = {side:fn(*params) for side,(fn,params) in jobs.items()}
                    review = grasp_review(measured,DIMS[kind])
                    elapsed = 1000*(perf_counter()-start)
                    if i:
                        costs.setdefault(kind+"_"+mode,[]).append(elapsed)
                    record = dict(kind=kind,measured=measured,review=review)
                    if name in records and records[name] != record:
                        raise AssertionError("inconsistent result: "+name)
                    records[name] = record
    finally:
        worker.close()
    return records, {key:stats(v) for key,v in costs.items()}


def placements():
    rows, times = {}, []
    for key,(depth,lift,carry,side,height,dims,_),near in samples():
        for i in range(4):
            start = perf_counter()
            support = surface_from_depth(depth,height,DIMS["long"])
            offsets = in_hand(Wrist(lift,side),dims)
            raw = compare(support,offsets,lift,carry,side,dims,near)
            review = seat_offset(raw)
            if i:
                times.append(1000*(perf_counter()-start))
        rows[key] = dict(review=review,wrist=raw["wrist"],direct=raw["direct"])
    return rows,stats(times)


def boards():
    failed = checker(trial_supports(),2)
    positive = checker(prior_supports("board3_start",786),2)
    short = checker(prior_supports("bsync_start",843),5)
    logs = list(map(json.loads, read(ROOT/(PREFIX+"松手_run.jsonl")).splitlines()))
    end = next(r for r in logs if r.get("label")=="carry_to_supports" and r["event"]=="paired_end")
    q = [end["q_left"],end["q_right"]]
    source = ROOT.parents[1]/".tmp/longboard_v1/download_carry/above_supports_depth.bin"
    hover = read(source)
    assert sha256(hover).hexdigest()==next(r["frames"]["depth"]["sha256"] for r in logs
                                        if r.get("label")=="above_supports")
    output, times = {}, []
    for height in (851,855,858,860):
        goal = dict(failed.goal,support_z=height/1000-.020)
        surface = board_surface(decode_depth(hover),goal,failed.dims)
        result = failed.assess(surface)
        if result["action"]=="align":
            try:
                result["candidate"] = servo_candidate(q,surface,failed.goal)
            except ValueError as exc:
                result["candidate_error"] = str(exc)
        output[f"hover_{height}"] = dict(surface=surface,review=result)
    for key,check,phase,file in (
        ("failed_seat",failed,"seat",ROOT/(PREFIX+"松手_seated_depth.bin")),
        ("failed_open",failed,"release",ROOT/(PREFIX+"松手_after_release_depth.bin")),
        ("failed_exit",failed,"verify",ROOT/(PREFIX+"撤手_parked_depth.bin")),
        ("long_seat",positive,"seat",OLD/"board3_jseat_depth.bin"),
        ("long_exit",positive,"verify",OLD/"board3_mwithdraw_depth.bin"),
        ("short_seat",short,"seat",OLD/"bs2_teequalize_depth.bin"),
        ("short_exit",short,"verify",OLD/"bs2_tgwithdraw_depth.bin")):
        raw = read(file)
        for i in range(6):
            start = perf_counter()
            surface = board_surface(decode_depth(raw),check.goal,check.dims)
            result = check.check(phase,surface)
            if i:
                times.append(1000*(perf_counter()-start))
        output[key] = dict(surface=surface,review=result)
    return output,stats(times)


def tower_top():
    depth = decode_depth(read(OLD/"bs2_tgwithdraw_depth.bin"))
    boards = parts_at(depth,"short",864)
    if len(boards) != 1:
        raise ValueError("missing upper platform")
    board = boards[0]
    observed = dict(upper_board=dict(center=(np.array(board["center"])/1000).tolist(),
                                     axis=board["axis"],dims=DIMS["short"],placed=True,
                                     support_z=board["height"]/1000-DIMS["short"][2]),
                    cap={},roof={})
    output = {}
    for stage,index,phase in (("tmcapseat",6,"seat"),("tocapwithdraw",6,"verify"),
                              ("ulfinalexit",7,"verify"),("umstableview",7,"verify")):
        skill = task()[index]
        goal = relative_goal(skill, observed)
        depth = decode_depth(read(OLD/("bs2_"+stage+"_depth.bin")))
        head = read(OLD/("bs2_"+stage+"_head.jpg")) if index == 7 else None
        dims = DIMS[skill.part]
        measurement = measured_top(depth,skill.part,goal,goal["support_z"]+dims[2],head)
        report = place_review(skill,observed,dict(measured_pose=measurement),None,phase)
        output[stage] = dict(goal=goal,measurement=measurement,review=report)
        if stage=="tocapwithdraw" and measurement:
            observed["cap"] = dict(measurement,dims=dims,placed=True,support_z=goal["support_z"])
    return output


def main():
    # Prevent oversubscription of OpenCV's internal pool when processing two wrists.
    cv2.setNumThreads(1)
    cases = original_cases()
    video = video_replay()
    grasp, timing = wrists(cases)
    post,timing["post_place"] = placements()
    board,timing["bridge_place"] = boards()
    for step in sorted({r["stage"] for r in video}):
        seq = [r for r in video if r["stage"]==step]
        print(step,len(seq),Counter(r["decision"] for r in seq))
    print("grasp", Counter(r["review"]["action"] for r in grasp.values()))
    print("place", {k:r["review"]["action"] for k,r in post.items()})
    print("bridge", {k:r["review"]["action"] for k,r in board.items()})
    print(timing)
    result = dict(source="offline",video=video,grasp=grasp,post=post,board=board,
                  corrections=observed_corrections(), proposals=proposals(cases),top=tower_top(),
                  timing=timing,sha256=SOURCES)
    (ROOT/"Align_离线验证.json").write_text(json.dumps(result,indent=2,ensure_ascii=False,
                            allow_nan=False,default=lambda v:v.tolist()),encoding="utf8")


if __name__=="__main__":
    main()
