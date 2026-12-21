"""Blind replay of archived SDK views. Send neither filenames nor future outcomes."""
import base64
import hashlib
import io
import json
from pathlib import Path
import random
import sys
import tarfile
from PIL import Image

HERE=Path(__file__).resolve().parent
CAPTURES=HERE.parents[1]/".tmp/sdk-tower"
SCENES=[
    ("r03_working","clear"),
    ("first_board_done","clear"),
    ("dual_board_slip_state","slip"),
    ("dual_camera_up_inboard_held","held"),
    ("r06_short_dual_held","held"),
    ("r06_short_done","clear"),
    ("r07_roof_at_rightedge","offset"),
    ("r07_homed_after_tower","complete"),
]
LABELS={
    "clear":"桌面正常，当前没有搬运中的木板，塔还没完成",
    "slip":"双手试抬或搬运时木板单侧脱开",
    "held":"两爪夹着同一块木板",
    "offset":"右手拿着绿色屋顶，落点偏离顶块中心",
    "complete":"塔已搭完，绿色屋顶已放好，双手已撤离",
    "unknown":"画面不足以判断",
}
def build():
    prompts=[]
    images={}
    for i,(name,_) in enumerate(SCENES):
        d=CAPTURES/name
        state=json.loads((d/"meta.json").read_bytes())["joints"]
        grip=[round(state[s+"_arm_gripper"],4) for s in ("left","right")]
        for width in (320,640):
            keys=[]
            for cam in ("head","left","right"):
                with Image.open(d/(cam+".jpg")) as src:
                    view=src.convert("RGB")
                    view.thumbnail((width,width),Image.Resampling.LANCZOS)
                buf=io.BytesIO()
                view.save(buf,format="PNG")
                raw=buf.getvalue()
                key=hashlib.sha256(raw).hexdigest()
                images[key]=base64.b64encode(raw).decode("ascii")
                keys.append(key)
            for mode in (["rgb","sensor","reversed"] if width==320 else ["sensor"]):
                menu=list(LABELS)
                if mode=="reversed":
                    menu.reverse()
                text="双臂搭塔的头部、左腕和右腕实拍。只按可见证据选当前现场的一项描述，返回英文标签。"
                if mode!="rgb":
                    text+=f"左右夹爪读数为{grip}弧度，数值越大越张开。若双手正在夹板且两爪开度明显不一致，需考虑单侧抓空。"
                text+="\n"+"\n".join(f"{k} {LABELS[k]}" for k in menu)
                prompts.append(dict(key=i,mode=mode+str(width),prompt=text,images=keys,
                                    grammar="root ::= "+" | ".join(json.dumps(k) for k in LABELS)))
    random.Random(65).shuffle(prompts)
    with tarfile.open(HERE/"操作回放输入.tgz","w:gz") as archive:
        for key,obj in (("driver_images.json",images),("precision_inputs.json",prompts)):
            b=json.dumps(obj,ensure_ascii=False).encode()
            info=tarfile.TarInfo(key)
            info.size=len(b)
            archive.addfile(info,io.BytesIO(b))
        for name in ("b0.py","precision.sh"):
            archive.add(HERE.parent/"Qwen4接管与技能驾驶"/name,arcname=name)
    print(len(prompts),len(images))

def report():
    import csv
    from statistics import median
    rows=[json.loads(r) for r in (HERE/"操作回放输出.jsonl").read_text().splitlines()]
    assert len(rows)==len({(r["key"],r["mode"]) for r in rows})==4*len(SCENES)
    scores=[]
    modes=["rgb320","sensor320","reversed320","sensor640"]
    for i,(name,label) in enumerate(SCENES):
        pred={x["mode"]:x["answer"] for x in rows if x["key"]==i}
        scores.append(dict(snapshot=name,review=label,**pred))
    with (HERE/"操作现场识别.csv").open("w",encoding="utf-8-sig",newline="") as f:
        w=csv.DictWriter(f,fieldnames=["snapshot","review",*modes])
        w.writeheader()
        w.writerows(scores)
    for m in modes:
        print(m,sum(s["review"]==s[m] for s in scores),round(median(s["total_ms"] for s in rows if s["mode"]==m)))
    print("order changed",sum(s["sensor320"]!=s["reversed320"] for s in scores))

if __name__=="__main__":
    report() if "score" in sys.argv else build()
