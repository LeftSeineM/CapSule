"""Paired Q4 replay. No scene name, review label or later observation enters the request."""
import base64
import csv
import hashlib
import io
import json
import random
import subprocess
import sys
import tarfile
from pathlib import Path
from statistics import median
from PIL import Image
from real_q4_replay import CAPTURES,HERE,SCENES
from verify_skill import local_views,payload

ROOT=HERE.parents[1]
MOVIES=ROOT/"AAAA成果展示/木块抓取真机首测"
# Replay stage metadata replaces the current skill name. It never restricts the answer set.
DEV_STAGES=["survey","survey","board","board","board","survey","top","top"]
# These additional SDK images were not used to design the prompts. They share
# sessions with the original images. Shared events are explicitly marked.
ADDED=[
    ("pillars_done","clear","survey","extra"),
    ("left_middle_done","clear","survey","extra"),
    ("upper_supports_open","clear","survey","extra"),
    ("r06_cap_done","clear","top","extra"),
    ("03_base_board_contactheld:test_lift","held","board","extra"),
    ("07_upper_board_contactheldfixedcloth:test_lift","held","board","extra"),
    ("r06_tower_final","complete","top","related"),
    ("03_upper_board_contactheld:slip","slip","board","related"),
]
CASES=[(n,l,s,"dev") for (n,l),s in zip(SCENES,DEV_STAGES,strict=True)]+ADDED
MODES=["base","phase","crop","examples","past","guide","joint","no_grip",
       "base_rev","phase_rev","guide_rev","joint_rev"]
MOVIE_NAMES=[("SDK搭塔65_三视角全程.mp4","SDK搭塔65_三视角来源.json"),
             ("SDK搭塔65_续搭三件_三视角全程.mp4","SDK搭塔65_续搭三件_录像来源.json")]
STORE={}


def encode(view,width=640):
    v=view.copy()
    v.thumbnail((width,width),Image.Resampling.LANCZOS)
    buf=io.BytesIO()
    v.save(buf,format="PNG")
    raw=buf.getvalue()
    key=hashlib.sha256(raw).hexdigest()
    STORE[key]=base64.b64encode(raw).decode()
    return key


def simulated():
    # Read archived camera strips only, in fixed order. No ground truth or score.
    with tarfile.open(HERE/"269709.tar") as tar:
        return [encode(Image.open(io.BytesIO(tar.extractfile(f"269709/{i:06d}.jpg").read())).convert("RGB"),800)
                for i in (119,123)]


def views(name):
    if ":" in name:
        directory,step=name.split(":")
        folder=CAPTURES/("tower-sdk-65-"+directory)
        paths=[folder/f"{step}_{k}.jpg" for k in ("head","left_wrist","right_wrist")]
        grip=json.loads((folder/"result.json").read_bytes())["lifted_hold_rad"]
        clip=int(directory.startswith("07"))
        at={"03_base_board_contactheld":1118.24,"03_upper_board_contactheld":2867.98,
            "07_upper_board_contactheldfixedcloth":289.99}[directory]
    else:
        folder=CAPTURES/name
        paths=[folder/f"{k}.jpg" for k in ("head","left","right")]
        meta=json.loads((folder/"meta.json").read_bytes())
        grip=[meta["joints"][s+"_arm_gripper"] for s in ("left","right")]
        t=meta["sdk_paths"]["left"]["header"]["stamp"]
        epoch=t["sec"]+t.get("nanosec",0)*1e-9
        clip=int(epoch>=1796916388)
        at=epoch-json.loads((MOVIES/MOVIE_NAMES[clip][1]).read_bytes())["first_epoch"]
    return [Image.open(p).convert("RGB") for p in paths],grip,clip,at


def earlier(clip,at):
    video,manifest=MOVIE_NAMES[clip]
    duration=json.loads((MOVIES/manifest).read_bytes())["wall_s"]
    # Leave five seconds between the historical frame and the time anchor:
    # the SDK snapshot was assembled sequentially and not hardware synchronized.
    when=min(duration,at)-5.
    if when<0:
        raise ValueError("no prior frame")
    raw=subprocess.check_output(["ffmpeg","-v","error","-ss",str(when),"-i",str(MOVIES/video),
        "-frames:v","1","-vf","crop=1440:356:0:28","-f","image2pipe","-c:v","png","pipe:1"])
    view=Image.open(io.BytesIO(raw)).convert("RGB")
    return view,when


def build():
    prompts=[]
    index=[]
    demo=simulated()
    panel=Image.new("RGB",(1000,114*len(CASES)),"#dee5ea")
    from PIL import ImageDraw
    draw=ImageDraw.Draw(panel)
    for i,(name,label,stage,split) in enumerate(CASES):
        now,grip,clip,at=views(name)
        prev,when=earlier(clip,at)
        keys=[[encode(im) for im in group] for group in (now,local_views(now))]
        prior=encode(prev,800)
        index.append(dict(key=i,source=name,label=label,stage=stage,split=split,
                          grip=grip,clip=MOVIE_NAMES[clip][0],anchor_s=round(at,3),earlier_s=round(when,3),
                          gap_s=round(at-when,3)))
        for mode in MODES:
            prompts.append(dict(key=i,mode=mode,**payload(keys,mode,stage,grip,prior,demo)))
        for x,im,w in zip([50,367,566,765],[prev,*now],[310,190,190,190]):
            im.thumbnail((w,110))
            panel.paste(im,(x,114*i))
        draw.text((8,114*i+44),f"{i:02d}",fill="#193849")
    panel.save(HERE/"现场时序复核.jpg",quality=92)
    # Validate the baseline by exact text and image hash, not by comparing just labels.
    with tarfile.open(HERE/"操作回放输入.tgz") as old:
        archived=json.load(old.extractfile("precision_inputs.json"))
    for p in archived:
        if p["mode"]=="sensor640":
            m=next(x for x in prompts if x["mode"]=="base" and x["key"]==p["key"])
            assert all(p[k]==m[k] for k in ("prompt","images","grammar"))
    (HERE/"时序样本.json").write_text(json.dumps(index,indent=2,ensure_ascii=False),encoding="utf8")
    random.Random(12065).shuffle(prompts)
    with tarfile.open(HERE/"阶段对照输入.tgz","w:gz",compresslevel=2) as output:
        for name,data in (("driver_images.json",STORE),("precision_inputs.json",prompts)):
            raw=json.dumps(data,ensure_ascii=False).encode()
            member=tarfile.TarInfo(name)
            member.size=len(raw)
            output.addfile(member,io.BytesIO(raw))
        for name in ("precision.sh","b0.py"):
            output.add(HERE.parent/"Qwen4接管与技能驾驶"/name,arcname=name)
    print("requests",len(prompts),"unique images",len(STORE))


def report():
    data=[json.loads(l) for l in (HERE/"阶段对照输出.jsonl").read_text().splitlines()]
    with tarfile.open(HERE/"阶段对照输入.tgz") as t:
        queries=json.load(t.extractfile("precision_inputs.json"))
    assert len(data)==len(queries)==len(CASES)*len(MODES)
    answers={}
    for q,r in zip(queries,data,strict=True):
        k=(r["key"],r["mode"])
        assert k==(q["key"],q["mode"]) and r["timings"]["cache_n"]==0 and k not in answers
        answers[k]=r
    records=[dict(key=i,source=name,review=label,stage=phase,split=split,
                  **{m:answers[i,m]["answer"] for m in MODES})
             for i,(name,label,phase,split) in enumerate(CASES)]
    stats=[]
    for mode in MODES:
        times=sorted(answers[i,mode]["total_ms"] for i in range(len(CASES)))
        s=dict(mode=mode,median_ms=round(median(times),1),p95_ms=round(times[-1],1))
        for group in ("dev","extra","related"):
            cases=[x for x in records if x["split"]==group]
            s[group]=sum(x[mode]==x["review"] for x in cases)
        if mode+"_rev" in MODES:
            s["order_same"]=sum(x[mode]==x[mode+"_rev"] for x in records)
        stats.append(s)
        print(s)
    for name,items in (("阶段对照逐条.csv",records),("阶段对照统计.csv",stats)):
        with (HERE/name).open("w",encoding="utf-8-sig",newline="") as f:
            w=csv.DictWriter(f,fieldnames=items[0].keys())
            w.writeheader()
            w.writerows(items)


if __name__=="__main__":
    report() if "score" in sys.argv else build()
