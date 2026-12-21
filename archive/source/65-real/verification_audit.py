"""Check sample accounting, evidence controls and the retrospective intent ablation."""
import csv
import hashlib
import json
import tarfile
from statistics import median
from verify_bench import HERE,views
from verify_parts import ALL
from verify_frozen import EXTRA
from review_skill import assess_board,decode


def read(name):
    with (HERE/name).open(encoding="utf-8-sig") as f:
        return list(csv.DictReader(f))


def main():
    hashes={"阶段对照":"b392b5127ae5a4f1fc18fc9f860b5017f2b64d29e33239388c989105d998a235",
            "分步检查":"ba48ec96fb208453e4b55d41d3ccbb59dd7feb94433f2188630c6823ab952e4f",
            "冻结复查":"d33e917bb757cd498aef669ebb2736ff2f955fbeab2ff44f816b0b05a8584a24"}
    counts={}
    for run,digest in hashes.items():
        buf=(HERE/(run+"输出.jsonl")).read_bytes()
        assert hashlib.sha256(buf).hexdigest()==digest
        with tarfile.open(HERE/(run+"输入.tgz")) as pack:
            queries=json.load(pack.extractfile("precision_inputs.json"))
        for q,raw in zip(queries,buf.splitlines(),strict=True):
            r=json.loads(raw)
            assert (q["key"],q["mode"])==(r["key"],r["mode"])
            assert r["timings"]["cache_n"]==0 and r["total_ms"]>=r["first_ms"]>0
        counts[run]=len(queries)
    base=read("阶段对照逐条.csv")
    old=read("操作现场识别.csv")
    assert [x["base"] for x in base[:8]]==[x["sensor640"] for x in old]
    parts=read("分步检查逐条.csv")
    extra=read("冻结复查逐条.csv")
    assert len(parts)==len(ALL) and len(extra)==len(EXTRA)
    metrics={"requests":counts}
    for group,rows in [("dev",parts[:8]),("extra",parts[8:14]),("related",parts[14:16]),
                       ("control",parts[16:]),("frozen",[r for r in extra if r["reference"]!="one_side"])]:
        metrics[group]=dict(n=len(rows),median_ms=round(median(float(x["ms_grip"]) for x in rows),1),
                            matched=sum(r["state_grip"]==r.get("review",r.get("reference")) for r in rows),
                            reverse_matched=sum(r["state_grip_rev"]==r.get("review",r.get("reference")) for r in rows),
                            stable=sum(r["words_grip"]==r["words_grip_rev"] for r in rows))
    board=[]
    for row in parts+extra:
        if row["stage"]!="board":
            continue
        _,g,_,_=views(row["name"])
        words=row["words_grip"].split("/")
        reverse=row["words_grip_rev"].split("/")
        review=row.get("review",row.get("reference"))
        board.append(dict(scene=row["name"],review=review,opening_only=decode(True,[
                      "grasp" if .40<=v<=.66 else "free" for v in g]),
                      q4=words,grip=g,without_command=assess_board(words,g),
                      if_hold_both=assess_board(words,g,command="hold_both",reverse=reverse),
                      if_open_right=assess_board(words,g,command="open_right",reverse=reverse)))
    rated=[b for b in board if b["review"]!="one_side"]
    metrics["opening_control"]=dict(n=len(rated),matched=sum(b["opening_only"]==b["review"] for b in rated))
    retry=next(b for b in board if b["review"]=="one_side")
    assert retry["without_command"]=="one_side_only" and retry["if_open_right"]=="intentional_regrasp"
    assert retry["if_hold_both"]=="suspected_loss"
    assert assess_board(["grasp","free"],[.54,.24],command="hold_both",reverse=["grasp","grasp"])=="reobserve"
    print(metrics)
    (HERE/"分步诊断复核.json").write_text(json.dumps(dict(metrics=metrics,board_diagnostics=board),
                                           ensure_ascii=False,indent=2),encoding="utf8")


if __name__=="__main__":
    main()
