"""Independent replay of readbacks. Accept only sensor packets from the controller."""
from pathlib import Path
from collections import Counter
import csv
import hashlib
import io
import json
import subprocess
import tarfile
import numpy as np
from robot import fk,HOME
from vision import cloud,find_top,DIMS

ROOT=Path(__file__).resolve().parent


def evaluate(job):
    row=json.loads((ROOT/(job+".json")).read_bytes())
    duration=float(subprocess.check_output(["ffprobe","-v","error","-show_entries","format=duration",
                     "-of","csv=p=0",str(ROOT/(job+".mp4"))]))
    assert abs(duration-row["wall"])<.11
    result=dict(job=job,mode=row["mode"],status=row["status"],wall_s=round(row["wall"],3),video_s=duration,
                rtf=round(row["rtf"],6),lag_p95_s=round(row["clock_lag_p95"],3),
                frames=row["frame_count"],sensor_dt=round(row["sensor_publish_p50"],3),
                waits_s=round(row["decision_wait"],3),places=row["placements"])
    with tarfile.open(ROOT/(job+".tar")) as archive:
        def get(name):
            return archive.extractfile(job+"/"+name)
        def obs(label):
            data=np.load(io.BytesIO(get("obs_"+label+".npz").read()),allow_pickle=False)
            assert set(data.files)=={"head","left","right","depth","q","grip","stamp","published","completed","seq"}
            return data
        survey=obs("survey")
        assert survey["depth"].dtype==np.uint16
        assert survey["depth"].shape==survey["head"].shape[:2]==(360,640)
        assert survey["left"].shape==survey["right"].shape==(360,480,3)
        events=[json.loads(l) for l in get("events.jsonl")]
        inventory=next(r for r in events if r["event"]=="scan")
        assert Counter(x["kind"] for x in inventory["objects"])==Counter(post=4,long=1,short=1,cap=1,roof=1)
        steps=json.load(get("timing.json"))["commands"]
        if len(steps)>41:
            spans=[]
            for line in get("readings.jsonl"):
                stamp,wall,step,q=json.loads(line)
                if steps[38][1]<=stamp<steps[41][1]:
                    q=np.asarray(q)
                    a,b=[fk(i,q[i,:6])[0] for i in range(2)]
                    spans.append(np.linalg.norm(a-b)*1000)
            result.update(span_min_mm=round(min(spans),3),span_max_mm=round(max(spans),3))
        if row["status"]=="placements_verified":
            horizontal="orientation" in row
            assert len(steps)==(65 if horizontal else 58) and steps[-1][0]=='home' and row["placements"]==8
            targets=[e for e in events if e["event"]=="plan"]
            final=targets[-1]["goal"]
            assert targets[-1]["kind"]=="roof"
            if horizontal:
                def axis_at(label,kind,bottom):
                    packet=obs(label)
                    found=find_top(cloud(packet["depth"]),packet["head"],kind,bottom)
                    assert len(found)==1
                    return found[0]["axis"]
                across=axis_at("36_after","short",targets[5]["goal"][2])
                cap=axis_at("43_after","cap",targets[6]["goal"][2])
                def delta(v):
                    return float(np.degrees(np.arccos(np.clip(abs(across@v),0,1))))
                result["cap_angle_deg"]=round(delta(cap),2)
                assert result["cap_angle_deg"]<=10
                errors=[]
            centers=[]
            for i in range(3):
                data=obs("home"+str(i))
                assert np.min(data["grip"])>.60 and np.max(abs(data["q"]-HOME))<.06
                visible=find_top(cloud(data["depth"]),data["head"],"roof",final[2])
                assert len(visible)==1
                centers.append(visible[0]["xy"])
                if horizontal:
                    x,y=visible[0]["axis"]
                    errors.append(delta(np.array([-y,x])))
            if horizontal:
                assert max(errors)<=10
                result["roof_angle_max_deg"]=round(max(errors),2)
            drift=np.max(np.linalg.norm(np.subtract(centers,centers[0]),axis=1))
            offset=np.max(np.linalg.norm(np.subtract(centers,final[:2]),axis=1))
            result.update(roof_drift_mm=round(1000*drift,3),roof_offset_mm=round(1000*offset,3))
            assert drift<.006 and offset<.018
        if len(row["decisions"])==2:
            d=row["decisions"][1]
            result.update(order="".join(k["arm"] for k in row["decisions"]),
                          upper_wait_ms=round(1000*d["wait"],1),upper_preview=d["ahead"],
                          upper_inference_ms=round(1000*d["inference"],1))
    return result


if __name__=="__main__":
    # 270880 used a retired environment check; keep the recording as a development trace.
    results=[evaluate(p.stem) for p in sorted(ROOT.glob("2*.mp4")) if p.stem.isdigit() and p.stem!="270880"]
    fields=list(dict.fromkeys(k for r in results for k in r))
    with (ROOT/"对照指标.csv").open("w",encoding="utf-8-sig",newline="") as f:
        w=csv.DictWriter(f,fieldnames=fields)
        w.writeheader()
        w.writerows(results)
    print(len(results),"validated")
    files=[f for f in sorted(ROOT.iterdir()) if f.is_file() and f.name!="SHA256.txt"]
    (ROOT/"SHA256.txt").write_text("".join(hashlib.sha256(f.read_bytes()).hexdigest()+"  "+f.name+"\n" for f in files),encoding="utf8")
