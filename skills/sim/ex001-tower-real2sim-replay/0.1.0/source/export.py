"""Extract display geometry and per-frame transforms from MuJoCo for local WebGL."""

import numpy as np, mujoco as mj, base64, json, math
from pathlib import Path

P = Path(__file__).resolve().parent


def read(f):
    return json.loads((P / f).read_bytes())


m = mj.MjModel.from_xml_path(str(P / "scene.xml"))
d = mj.MjData(m)


def pack(a, tp):
    return base64.b64encode(np.array(a, dtype=tp).tobytes()).decode()


def cube(half):
    v = np.array([[x, y, z] for x in [-1, 1] for y in [-1, 1] for z in [-1, 1]]) * half
    f = []
    for face in [
        [0, 1, 3, 2],
        [4, 6, 7, 5],
        [0, 4, 5, 1],
        [2, 3, 7, 6],
        [0, 2, 6, 4],
        [1, 5, 7, 3],
    ]:
        a, b, c, e = face
        f.extend([[a, b, c], [a, c, e]])
    return v, np.array(f)


def export():
    selected = [
        i for i in range(m.ngeom) if m.geom_rgba[i, 3] > 0.1 and i not in (1, 2)
    ]
    geoms = []
    meshes = {}
    for i in selected:
        name = m.geom(i).name
        if m.geom_type[i] == mj.mjtGeom.mjGEOM_MESH:
            k = m.geom_dataid[i]
            key = m.mesh(k).name
            vs = m.mesh_vertadr[k]
            fs = m.mesh_faceadr[k]
            v = m.mesh_vert[vs : vs + m.mesh_vertnum[k]]
            f = m.mesh_face[fs : fs + m.mesh_facenum[k]]
        else:
            key = "box" + str(i)
            v, f = cube(m.geom_size[i])
        if key not in meshes:
            assert np.max(f) < 65535
            meshes[key] = [pack(v, "<f4"), pack(f, "<u2")]
        c = m.geom_rgba[i, :3].tolist()
        if name == "table":
            c = [0.43, 0.51, 0.58]
        if "base_geom" in name:
            c = [0.98, 0.7, 0.31]
        geoms.append([key, c, name])
    marks = []
    values = []
    tele = []
    for n in [1, 2, 3]:
        meta = read(f"track{n}.json")
        track = dict(np.load(P / f"track{n}.npz"))
        for j, event in enumerate(meta["events"]):
            group = (
                ("左底柱" if j < 12 else "右底柱" if j < 24 else "长板初次对中")
                if n == 1
                else ("左右腕分手对中" if n == 2 else "长板差量下探")
            )
            first = max(0, event["t0"] - 0.25)
            last = event["t1"] + 0.5
            N = int(np.ceil((last - first) * 15))
            marks.append(
                dict(
                    track=n,
                    group=group,
                    index=len(marks),
                    at=len(values) / 15,
                    label=event["label"],
                    source_start=first,
                    request=event["t0"],
                    end=event["t1"],
                    clip_end=last,
                    snapshot=event["id"],
                    outcome=event["result"],
                )
            )
            for frame in range(N):
                t = min(event["t1"], first + frame / 15)
                sid = np.searchsorted(track["times"], t)
                d.qpos[:] = track["qpos"][sid]
                mj.mj_forward(m, d)
                values.append(np.hstack((d.geom_xmat[selected], d.geom_xpos[selected])))
                tele.append(
                    [
                        *(
                            1000 * (d.site(s + "_tcp").xpos[2] - 0.75280806)
                            for s in ("left", "right")
                        ),
                        2 * d.qpos[6] + 0.13,
                        2 * d.qpos[14] + 0.13,
                    ]
                )
    result = dict(
        geoms=geoms,
        meshes=meshes,
        poses=pack(values, "<f4"),
        tele=pack(tele, "<f4"),
        chapters=marks,
        fps=15,
        duration=len(values) / 15,
    )
    (P / "web.json").write_text(
        json.dumps(result, ensure_ascii=False, separators=(",", ":")), encoding="utf8"
    )
    print(len(values), len(selected), len(meshes), result["duration"])


if __name__ == "__main__":
    export()
