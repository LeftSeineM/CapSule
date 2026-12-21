"""Build uncut wall-clock presentation video from camera publications and command receipts."""
import bisect
import io
import json
import math
from pathlib import Path
import subprocess
import sys
import tarfile
import numpy as np
from PIL import Image,ImageDraw,ImageFont

ROOT=Path(__file__).resolve().parent
font=ImageFont.truetype("C:/Windows/Fonts/msyh.ttc",19)
small=ImageFont.truetype("C:/Windows/Fonts/msyh.ttc",16)
bold=ImageFont.truetype("C:/Windows/Fonts/msyhbd.ttc",22)
phases={"survey":"进入观察位","approach":"接近与对齐","close":"合爪","lift":"试抬","carry":"搬运",
        "place":"落放","release":"松爪","withdraw":"撤离","home":"归位"}
objects=["底柱 1","底柱 2","双臂架长板","上柱 1","上柱 2","双臂架短板","顶部小块","三角屋顶"]
FPS=10


def film(id,mode):
    with tarfile.open(ROOT/f"{id}.tar") as t:
        members={Path(f.name).name:t.extractfile(f).read() for f in t if f.isfile()}
    def lines(name):
        return [json.loads(r) for r in members[name].splitlines()]
    meta=json.loads(members["timing.json"])
    status=json.loads(members["report.json"])["status"]
    events=lines("events.jsonl")
    sol=any(e["event"]=="sol_order" for e in events)
    extra={"correct":"腕部校正","descend":"对齐后下探"}
    orientations=[e for e in events if e["event"]=="orientation"]
    labels=objects if not orientations else objects[:6]+["横放顶块","屋顶暂放换向","横放三角屋顶"]
    frames=lines("frames.jsonl")
    logs=lines("readings.jsonl")
    data=meta["commands"]
    wall=meta["wall"]
    start=meta.get("start",0)
    times=[x[2] for x in frames]
    assert times==sorted(times)
    ft=[row for row in events if row["event"]=="q4"]
    choices=[dict(layer=row['layer'],arm=row['choice'],inference=row['finished']-row['sent'],
                  start=row['start']-start,end=row['finished']-start,wait=row['wait'],
                  ahead=row['used_preview']) for row in ft]
    readings=np.array([r[:2] for r in logs])
    commands=[]
    for i,(action,sim,real,n) in enumerate(data):
        finish=float(np.interp(sim+n*.020,readings[:,0],readings[:,1]))
        commands.append([action,real,finish])
    goal=[r["goal"] for r in events if r["event"]=="plan"]
    drops=[r["matches"][0] for r in events if r["event"]=="visual_check" and len(r["matches"])==1]
    errors=[round(float(np.linalg.norm(np.subtract(x["xy"],g[:2]))*1000),2) for x,g in zip(drops,goal)]
    lag=readings[:,1]-readings[:,0]
    summary=dict(job=id,mode=mode,status=status,placements=len(drops),wall=wall,physics=meta["physics"],rtf=meta["rtf"],
                 clock_lag_p95=float(np.percentile(lag,95)),clock_lag_max=float(lag.max()),
                 frame_count=len(frames),sensor_publish_p50=float(np.median(np.diff(times))),
                 decisions=choices,decision_wait=sum(r["wait"] for r in choices),
                 motion_schedule_s=sum(c[2]-c[1] for c in commands),commands=commands,
                 visual_offset_mm=errors)
    print(id,mode,status,len(drops),round(wall,2),round(meta["rtf"],4),errors,choices,flush=True)
    if orientations:
        summary["orientation"]=orientations
        summary["placements"]=min(7,len(drops))+int(len(drops)==9)
        summary["transfers"]=len(drops)
    (ROOT/f"{id}.json").write_text(json.dumps(summary,indent=2,ensure_ascii=False),encoding="utf8")
    tmp=ROOT/(id+".part.mp4")
    proc=subprocess.Popen(["ffmpeg","-loglevel","error","-y","-f","rawvideo","-pix_fmt","rgb24",
        "-s","1280x470","-r",str(FPS),"-i","-","-c:v","libx264","-threads","4","-preset","veryfast",
        "-crf","18","-pix_fmt","yuv420p","-movflags","+faststart",str(tmp)],stdin=subprocess.PIPE)
    def pos(t):
        return int(127+1124*min(1,max(0,t/wall)))
    base=Image.new("RGB",(1280,470),"#101e2e")
    d=ImageDraw.Draw(base)
    d.text((18,8),"EX001   /   Isaac Sim      "+mode+"    ·    "+id,font=bold,fill="#ffb067")
    for name,y in [("腕部校正" if sol else "Q4 决策",398),("指令序列",426)]:
        d.text((16,y-6),name,font=small,fill="#e0e6ed")
        d.rectangle((127,y,1251,y+11),fill="#324352")
    for a,b,c in commands:
        d.rectangle((pos(b),426,max(pos(c),pos(b)),437),fill="#41ca9d")
        if a=="correct":
            d.rectangle((pos(b),398,max(pos(b)+2,pos(c)),409),fill="#ffae56")
    for choice in choices:
        d.rectangle((pos(choice["start"]),398,pos(choice["end"]),409),fill="#ffae56")
    d.text((127,440),"0 s",font=small,fill="#bfcbd9")
    d.text((1175,440),f"{wall:.1f} s",font=small,fill="#bfcbd9")
    prior=-2
    try:
        for i in range(math.ceil(wall*FPS)):
            sec=i/FPS
            frame=bisect.bisect_right(times,sec)-1
            image=base.copy()
            if frame!=prior:
                name="home.jpg" if frame<0 else f"{frames[frame][0]:06d}.jpg"
                view=Image.open(io.BytesIO(members[name])).convert("RGB").resize((1280,288))
                prior=frame
            image.paste(view,(0,46))
            d=ImageDraw.Draw(image)
            for x,title in zip((0,512,896),("头部","左腕","右腕")):
                d.rectangle((x,46,x+55,71),fill="#192637")
                d.text((x+8,46),title,font=small,fill="white")
            d.text((825,10),f"{sec:06.1f} / {wall:.1f} s     物理 {meta['rtf']:.3f}×",font=font,fill="white")
            label="感知与准备"
            transfer=-1
            for n,(action,begin,end) in enumerate(commands):
                if action=="approach":
                    transfer+=1
                if begin<=sec:
                    obj="" if action in ("survey","home") else labels[transfer]+"   /   "
                    label=obj+({**phases,**extra}[action] if sec<=end else "读取反馈与规划")
            if sec>=wall-.55:
                label={"placements_verified":"八件放置通过视觉复核 · 已归位","first_post_verified":"首根底柱复核通过"}.get(status,"未通过 · 已停止")
            d.text((17,348),label,font=bold,fill="white")
            detail="Sol 开局计划 · 本地执行" if sol else ""
            for row in choices:
                if sec>=row['start']:
                    detail=("上层" if row['layer'] else "底层")+(" · Q4 推理中" if sec<row['end'] else " · Q4 选择"+("右手" if row['arm']=="R" else "左手")+"先放")
            d.text((530,351),detail,font=font,fill="#ffc489")
            d.text((960,351),("归位首帧" if frame<0 else f"相机发布 {times[frame]:.2f} s"),font=small,fill="#dbe3eb")
            d.line((pos(sec),392,pos(sec),440),fill="white",width=2)
            proc.stdin.write(image.tobytes())
    finally:
        proc.stdin.close()
        code=proc.wait()
    assert code==0
    subprocess.run(["ffmpeg","-v","error","-xerror","-i",str(tmp),"-f","null","-"],check=True)
    tmp.replace(ROOT/(id+".mp4"))
    view.save(ROOT/f"{id}_终帧.jpg",quality=94)


if __name__=="__main__":
    film(sys.argv[1],sys.argv[2])
