from pathlib import Path
import sys, os, json, collections

D = Path(__file__).resolve().parent
W = D.parents[1]
sys.path[:0] = [
    str(D),
    str(W / ".tmp/cap_cv"),
    str(W / ".tmp"),
    str(W / ".tmp/sdk-tower"),
]
os.chdir(W)
import align_replay as ar

rows = ar.video_replay()
print(len(rows), collections.Counter((r["kind"], r["decision"]) for r in rows))
out = [{k: v for k, v in r.items() if k != "inputs"} for r in rows]
(D / "65_1219离线_整塔帧.json").write_text(
    json.dumps(dict(rows=out, sha=ar.SOURCES), indent=2)
)
