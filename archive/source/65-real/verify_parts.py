"""Offline stage-routed evidence probe. The operation code is provided, not predicted."""
import io
import tarfile
from review_skill import checks,decode
from statistics import median
import csv
import json
import random
import sys
from verify_bench import HERE,CASES,STORE,encode,views

CONTROLS=[
    ("dual_board_camera_up_actual","clear","board","control"),
    ("r06_short_contact_actual","clear","board","control"),
    ("r06_roof_recentred_ready","clear","top","control"),
    ("r06_roof_adjusted_ready","clear","top","control"),
]
ALL=CASES+CONTROLS
def build():
    requests=[]
    for i,(name,_,stage,_) in enumerate(ALL):
        imgs,g,_,_=views(name)
        requests.extend(checks(i,stage,[encode(x) for x in imgs],g))
    random.Random(12066).shuffle(requests)
    with tarfile.open(HERE/"分步检查输入.tgz","w:gz",compresslevel=2) as t:
        for name,data in (("driver_images.json",STORE),("precision_inputs.json",requests)):
            buf=json.dumps(data,ensure_ascii=False).encode()
            f=tarfile.TarInfo(name)
            f.size=len(buf)
            t.addfile(f,io.BytesIO(buf))
        for name in ("precision.sh","b0.py"):
            t.add(HERE.parent/"Qwen4接管与技能驾驶"/name,arcname=name)
    print(len(requests))


def report():
    out=[json.loads(x) for x in (HERE/"分步检查输出.jsonl").read_text().splitlines()]
    with tarfile.open(HERE/"分步检查输入.tgz") as t:
        sent=json.load(t.extractfile("precision_inputs.json"))
    assert len(sent)==len(out)
    preds={}
    for q,r in zip(sent,out,strict=True):
        k=(r["key"],r["mode"])
        assert k==(q["key"],q["mode"]) and k not in preds and r["timings"]["cache_n"]==0
        preds[k]=r
    rows=[]
    for i,(name,label,stage,split) in enumerate(ALL):
        board=stage=="board"
        parts=["left","right"] if board else ["roof"]
        row=dict(key=i,name=name,split=split,stage=stage,review=label)
        for mode in ("","_grip","_rev","_grip_rev"):
            replies=[preds[i,part+mode] for part in parts]
            words=[r["answer"] for r in replies]
            row["words"+mode]="/".join(words)
            row["state"+mode]=decode(board,words)
            row["ms"+mode]=round(sum(x["total_ms"] for x in replies),2)
        rows.append(row)
    with (HERE/"分步检查逐条.csv").open("w",encoding="utf-8-sig",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    for mode in ("","_grip","_rev","_grip_rev"):
        print(mode or "image", [sum(x["state"+mode]==x["review"] for x in rows if x["split"]==group)
                               for group in ("dev","extra","related","control")],
              "median_ms",median(x["ms"+mode] for x in rows))


if __name__=="__main__":
    report() if "score" in sys.argv else build()
