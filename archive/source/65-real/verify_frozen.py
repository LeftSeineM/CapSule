"""Additional archived snapshots. Keep the prompts and vocabulary from verify_parts fixed."""
import csv
import io
import json
import random
import sys
import tarfile
from statistics import median
from review_skill import checks,decode
from verify_bench import HERE,views,encode,STORE
from verify_parts import ALL

EXTRA=[
    ("dual_board_camera_up_held","board","slip"),
    ("dual_retry_table","board","slip"),
    ("dual_board_reset_contact","board","clear"),
    ("upper_board_actual_contact","board","clear"),
    ("board_contact_actual","board","held"),
    ("dual_board_camera_up_contact","board","clear"),
    ("r06_short_returned_table","board","held"),
    ("r07_before_requested_home","top","complete"),
    ("r06_roof_empty_contact","top","clear"),
    ("r06_tower_final_hold","top","complete"),
    # One-sided contact while preparing to retry is intentional; not a new slip.
    ("dual_camera_up_inboard_contact","board","one_side"),
    ("r06_cap_reinstall_actual","top","clear"),
]


def build():
    with tarfile.open(HERE/"分步检查输入.tgz") as t:
        old=json.load(t.extractfile("precision_inputs.json"))
        old_images=set(json.load(t.extractfile("driver_images.json")))
    bykey={(q["key"],q["mode"]):q for q in old}
    for i,(name,_,stage,_) in enumerate(ALL):
        frames,g,_,_=views(name)
        for q in checks(i,stage,[encode(x) for x in frames],g):
            assert q==bykey[i,q["mode"]]
    STORE.clear()
    requests=[]
    for i,(name,stage,_) in enumerate(EXTRA):
        frames,g,_,_=views(name)
        keys=[encode(x) for x in frames]
        assert not set(keys)&old_images
        requests.extend(checks(i,stage,keys,g))
    random.Random(271401).shuffle(requests)
    with tarfile.open(HERE/"冻结复查输入.tgz","w:gz",compresslevel=2) as tar:
        for name,obj in [("driver_images.json",STORE),("precision_inputs.json",requests)]:
            raw=json.dumps(obj,ensure_ascii=False).encode()
            member=tarfile.TarInfo(name)
            member.size=len(raw)
            tar.addfile(member,io.BytesIO(raw))
        for name in ("b0.py","precision.sh"):
            tar.add(HERE.parent/"Qwen4接管与技能驾驶"/name,arcname=name)
    print("requests",len(requests),"old request fields identical")


def report():
    with tarfile.open(HERE/"冻结复查输入.tgz") as t:
        sent=json.load(t.extractfile("precision_inputs.json"))
    replies=[json.loads(s) for s in (HERE/"冻结复查输出.jsonl").read_text().splitlines()]
    out={}
    for q,r in zip(sent,replies,strict=True):
        k=q["key"],q["mode"]
        assert k not in out and k==(r["key"],r["mode"]) and r["timings"]["cache_n"]==0
        out[k]=r
    rows=[]
    for i,(name,stage,reference) in enumerate(EXTRA):
        _,grip,_,_=views(name)
        row=dict(name=name,stage=stage,reference=reference)
        if stage=="board":
            row["opening_only"]=decode(True,["grasp" if .40<=g<=.66 else "free" for g in grip])
        else:
            row["opening_only"]=""
        for mode in ("","_grip","_rev","_grip_rev"):
            responses=[out[i,k+mode] for k in (("left","right") if stage=="board" else ("roof",))]
            words=[r["answer"] for r in responses]
            row["state"+mode]=decode(stage=="board",words)
            row["words"+mode]="/".join(words)
            row["ms"+mode]=sum(r["total_ms"] for r in responses)
        rows.append(row)
    with (HERE/"冻结复查逐条.csv").open("w",encoding="utf-8-sig",newline="") as f:
        writer=csv.DictWriter(f,fieldnames=rows[0].keys())
        writer.writeheader()
        writer.writerows(rows)
    for m in ("","_grip","_rev","_grip_rev"):
        rated=[r for r in rows if r["reference"]!="one_side"]
        print(m or "visual",sum(r["state"+m]==r["reference"] for r in rated),len(rated),
              round(median(r["ms"+m] for r in rated)))


if __name__=="__main__":
    report() if "score" in sys.argv else build()
