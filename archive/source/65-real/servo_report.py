"""Summarize completed EX001 shoulder-to-wrist experiments with no simulator state."""
from pathlib import Path
import csv, json, tarfile, hashlib
import numpy as np

base=Path(__file__).resolve().parent
runs=[288437,288438,288451,288452,288475,288476,288503,288504,288543,288544,288578,288579]
rows=[]
for job in runs:
    meta=json.loads((base/f"{job}.json").read_bytes())
    with tarfile.open(base/f"{job}.tar") as t:
        def read(name):
            return t.extractfile(f"{job}/{name}").read()
        timing=json.loads(read("timing.json"))
        opening_sha=hashlib.sha256(read("home.jpg")).hexdigest()
        events=list(map(json.loads,read("events.jsonl").splitlines()))
        frames=list(map(json.loads,read("frames.jsonl").splitlines()))
    checks=[r["matches"][0] for r in events if r["event"]=="visual_check" and len(r["matches"])==1]
    wrist=[r for r in events if r["event"]=="wrist"]
    def spacing(index,mm):
        if len(checks)<index+2:
            return None
        return abs(1000*np.linalg.norm(np.subtract(checks[index]["xy"],checks[index+1]["xy"]))-mm)
    def off(index):
        return meta["visual_offset_mm"][index] if len(checks)>index else None
    active=sum(n*.02 for name,sim,real,n in timing["commands"])
    interval=np.diff([f[2] for f in frames])
    row=dict(job=job,mode=meta["mode"],status=meta["status"],wall_s=meta["wall"],
             physics_s=meta["physics"],rtf=meta["rtf"],clock_lag_p95_s=meta["clock_lag_p95"],
             scheduled_physics_s=active,other_physics_s=meta["physics"]-active,
             publish_interval_p50_s=np.median(interval),publish_interval_p95_s=np.percentile(interval,95),
             corrections=sum(r["event"]=="correct" for r in events),
             first_post_mm=off(0),long_mm=off(2),short_mm=off(5),roof_mm=off(8),
             base_spacing_error_mm=spacing(0,280),upper_spacing_error_mm=spacing(3,170),
             opening_sha=opening_sha)
    rows.append({k:round(v,5) if isinstance(v,float) else v for k,v in row.items()})
    print(job,meta["status"],round(meta["wall"],2),round(active,2),round(meta["physics"]-active,2),
          [round(x,3) for x in [row["publish_interval_p95_s"],meta["clock_lag_p95"]]],
          [round(x["center_mm"],2) for x in wrist])
with (base/"伺服对照.csv").open("w",encoding="utf-8-sig",newline="") as f:
    writer=csv.DictWriter(f,fieldnames=list(rows[0]))
    writer.writeheader()
    writer.writerows(rows)
