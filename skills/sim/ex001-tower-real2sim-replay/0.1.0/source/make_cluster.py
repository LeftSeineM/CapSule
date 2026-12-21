from pathlib import Path
import numpy as np, json, shutil

P = Path(__file__).resolve().parent
W = P.parents[1]
D = W / "成果展示/Isaac_EX001搭塔"
C = P / "isaac"
C.mkdir(exist_ok=True)
src = W / ".tmp/pyrua_single_gpu"
shutil.copyfile(src / "calibration.json", C / "calibration.json")
rig = (src / "rig.py").read_text(encoding="utf8")
rig = (
    rig[: rig.index("    rng=np.random")]
    + '    layout=json.loads((ROOT/"layout.json").read_bytes())\n    z=layout["floor"]\n'
    + rig[rig.index('    solid("Worktop"') :]
)
rig = (
    rig[: rig.index("    # Placement recipe")]
    + """    names={}
    for i,item in enumerate(layout['parts']):
        kind=item['kind']
        name=f"Part{i}"
        names["/World/"+name]=kind
        size=CFG["dims"][kind]
        angle=item['yaw']
        pos=(*item['center'],z+size[2]/2+.0004)
"""
    + rig[rig.index('        if kind!="roof":') :]
)
(C / "rig.py").write_text(rig, encoding="utf8")
sc = json.loads((D / "65_1219离线_新布局.json").read_bytes())["scene"]
parts = []
for name, o in sc.items():
    kind = "post" if "base" in name or "spare" in name else name
    yaw = float(np.arctan2(*o["axis"][::-1]))
    parts.append(dict(label=name, kind=kind, center=o["center"], yaw=yaw))
(C / "layout.json").write_text(
    json.dumps(dict(floor=sc["long"]["support_z"], parts=parts), indent=2)
)
station = (src / "station.py").read_text(encoding="utf8")
station = (
    station[: station.index("    q=robot.data.default_joint_pos.clone()")]
    + """    from replay import simulate
    simulate(ctx,robot,cams,order,exposure,RUN)
"""
    + station[station.index("\n\ntry:\n    main()") :]
)
(C / "station.py").write_text(station, encoding="utf8")
# Supply only archived control trajectories. Preserve all motion time, trim static waits.
r = json.loads((P / "track3.json").read_bytes())
t = np.load(P / "track3.npz")
times = t["times"]
q = t["qpos"][:, :16]
samples = []
for n, e in enumerate(r["events"]):
    stamps = np.arange(e["t0"] - 0.20, e["t1"] + 0.50, 0.004)
    v = np.stack([np.interp(stamps, times, x) for x in q.T], axis=1)
    samples.append(v)
np.savez_compressed(
    C / "input.npz", q=np.vstack(samples), counts=np.array([len(a) for a in samples])
)
(C / "timeline.json").write_text(
    json.dumps(
        [{k: e[k] for k in ("id", "label", "t0", "t1")} for e in r["events"]],
        ensure_ascii=False,
    )
)
launch = (src / "launch.sbatch").read_text(encoding="utf8")
launch = (
    """#!/bin/bash
set -eu
umask 077
cd "$SLURM_SUBMIT_DIR"
export RUN_DIR="$PWD/output"
mkdir "$RUN_DIR"
nvidia-smi --query-gpu=name,uuid,memory.total --format=csv > "$RUN_DIR/gpu.txt"
cat "$RUN_DIR/gpu.txt"
"""
    + launch[launch.index("export OPENBLAS") : launch.index(" || echo")]
    + """
ffmpeg -loglevel error -framerate 10 -i "$RUN_DIR/%06d.jpg" -c:v libx264 -pix_fmt yuv420p -crf 18 -preset fast "$RUN_DIR/replay.mp4"
(cd "$RUN_DIR" && sha256sum replay.mp4 summary.json feedback.npz gpu.txt > SHA256SUMS)
"""
)
(C / "launch.sbatch").write_bytes(launch.encode())
