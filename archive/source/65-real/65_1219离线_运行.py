"""Local-only batch replay. Inputs remain read-only. Refreshes this study's derived outputs."""
from pathlib import Path
import subprocess
import hashlib
import json
import sys
import time
import csv

root = Path(__file__).resolve().parent
prefix = "65_1219离线_"
def file(name):
    return root / (prefix + name)

def read(name):
    return json.loads(file(name).read_bytes())

def digest(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()

def main():
    times = {}
    for name in ["复算","录像","历史","对比","跟随","几何","接触"]:
        start = time.perf_counter()
        result = subprocess.run([sys.executable,"-B",str(file(name+".py"))],cwd=root,stdout=subprocess.PIPE,stderr=subprocess.STDOUT)
        if result.returncode:
            sys.stdout.buffer.write(result.stdout)
            raise SystemExit(result.returncode)
        times[name] = round(time.perf_counter()-start,3)
        print(name,times[name],flush=True)
    assert len(read("仿真回读.json")) == 5
    assert all(r["status"]=="placements_verified" for r in read("仿真回读.json"))
    assert "OK" in file("测试.txt").read_text(encoding="utf8").splitlines()[-1]
    with file("参数扫描.csv").open(encoding="utf-8-sig") as stream:
        assert len(list(csv.DictReader(stream)))==105
    for name in ["试抬对照.mp4","旧真机长板.mp4"]:
        subprocess.run(["ffmpeg","-v","error","-xerror","-i",str(file(name)),"-f","null","-"],check=True)
    hashes={p.name:digest(p) for p in root.glob(prefix+"*") if p!=file("核验.json")}
    sources=[str(n)+".tar" for n in (288437,288438,288475,288476,288544)]+["client.py","robot.py","servo.py","calibration.json","65_1219外移_全程.mp4","65_1219分手对中_全程.mp4","65号真机搭塔_整塔三视角展示.mp4"]
    file("核验.json").write_text(json.dumps(dict(script_wall_s=times,inputs={n:digest(root/n) for n in sources},outputs=hashes),ensure_ascii=False,indent=2),encoding="utf8")
if __name__ == "__main__":
    main()
