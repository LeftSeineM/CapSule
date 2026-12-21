"""Build local replay from archived FK, MJCF assets and recorded EX001 shots."""

from pathlib import Path
import os, sys, math, json, hashlib
import numpy as np
from scipy.spatial.transform import Rotation as Rot
import xml.etree.ElementTree as ET
import mujoco as mj

P = Path(__file__).resolve().parent
W = P.parents[1]
D = W / "成果展示/Isaac_EX001搭塔"
os.chdir(W)
sys.path[:0] = [
    str(D),
    str(W / ".tmp/cap_cv"),
    str(W / ".tmp"),
    str(W / ".tmp/sdk-tower"),
]
from robot import CAL, fk
from tower_clearance import arm_models, geometry

assets = W / "AAAA成果展示/具亮黑客松任务方案/X1Pro_D3/白桌灰墙_v8/resources"
A = W / ".tmp/tower_v2/scene"


def read(p):
    return json.loads(p.read_bytes())


def snap(id):
    return A / ("tempo-" + id)


def state(id):
    return read(snap(id) / "observe.json")["state"]


def fmt(x):
    return " ".join(f"{v:.10g}" for v in np.asarray(x).flat)


def quat(r):
    return fmt(np.roll(Rot.from_matrix(r).as_quat(), 1))


def put(parent, tag, **kw):
    return ET.SubElement(parent, tag, {k: str(v) for k, v in kw.items()})


def stl(file):
    raw = file.read_bytes()
    faces = np.frombuffer(raw, offset=84, dtype=geometry.rawtype)["v"].astype(float)
    # Grid clustering for display only. Collision meshes are separate.
    size = 0.0015 if "gripper" not in file.name else 0.00075
    points = faces.reshape(-1, 3)
    _, inv = np.unique(np.rint(points / size).astype(int), axis=0, return_inverse=True)
    inv = inv.ravel()
    vertices = np.stack(
        [np.bincount(inv, weights=v) / np.bincount(inv) for v in points.T], axis=1
    )
    indices = inv.reshape(-1, 3)
    valid = (np.diff(np.sort(indices, axis=1)) != 0).all(axis=1)
    indices = indices[valid]
    _, idx = np.unique(np.sort(indices, axis=1), axis=0, return_index=True)
    indices = indices[idx]
    tri = vertices[indices]
    normals = np.cross(tri[:, 1] - tri[:, 0], tri[:, 2] - tri[:, 0])
    keep = np.linalg.norm(normals, axis=1) > 1e-11
    return vertices, indices[keep]


def scene():
    root = ET.Element("mujoco", model="EX001 archive replay")
    put(root, "compiler", angle="radian", inertiafromgeom="false")
    put(root, "option", timestep=".002")
    visual = put(root, "visual")
    put(visual, "global", offwidth=960, offheight=720, azimuth=0, elevation=-38)
    put(visual, "quality", offsamples=2, shadowsize=2048)
    put(visual, "map", znear=0.004, zfar=8)
    put(
        visual,
        "headlight",
        ambient=".39 .40 .43",
        diffuse=".26 .26 .25",
        specular=".1 .1 .1",
    )
    put(root, "statistic", center=".56 0 .85", extent=1.15)
    world = put(root, "worldbody")
    asset = put(root, "asset")
    put(
        world,
        "light",
        pos=".32 -.3 2.2",
        dir=".2 .25 -1",
        directional="true",
        diffuse=".30 .30 .30",
        castshadow="true",
    )
    put(
        world,
        "geom",
        name="table",
        type="box",
        pos=".595 0 .73280806",
        size=".405 .62 .02",
        rgba=".71 .73 .76 1",
    )
    put(
        world,
        "geom",
        type="box",
        pos="1.115 0 1.12",
        size=".012 2 .95",
        rgba=".50 .53 .57 1",
        contype=0,
        conaffinity=0,
    )
    put(
        world,
        "geom",
        type="cylinder",
        size=".024 .0002",
        pos=".887 -.468 .753",
        rgba=".12 .14 .16 1",
        contype=0,
        conaffinity=0,
    )
    camflip = np.diag([1, -1, -1])
    put(
        world,
        "camera",
        name="head",
        pos=fmt(CAL["head"]),
        quat=quat(np.array(CAL["rotation"]) @ camflip),
        fovy=2 * np.degrees(np.arctan(360 / CAL["head_K"][4])),
    )
    arms = arm_models()
    for i, arm in enumerate(arms):
        side = ["left", "right"][i]
        parent = put(
            world,
            "body",
            name=side + "_mount",
            pos=fmt(arm.base[:3, 3]),
            quat=quat(arm.base[:3, :3]),
        )
        for idx, k in enumerate(arm.names + arm.jaws):
            name = arm.links[idx]
            mat = arm.fixed[k]
            node = put(
                parent, "body", name=name, pos=fmt(mat[:3, 3]), quat=quat(mat[:3, :3])
            )
            put(node, "joint", name=k, axis=fmt(arm.axes[k]), type="hinge")
            put(node, "inertial", pos="0 0 0", mass=".1", diaginertia=".001 .001 .001")
            if idx < 6:
                parent = node
            if idx == 5:
                put(
                    node,
                    "site",
                    name=side + "_tcp",
                    pos=fmt(CAL["tcp"]),
                    size=0.002,
                    rgba="0 0 0 0",
                )
                camera = np.array(CAL["wrist"][i]["T"]).reshape(4, 4)
                put(
                    node,
                    "camera",
                    name=side,
                    pos=fmt(camera[:3, 3]),
                    quat=quat(camera[:3, :3] @ camflip),
                    fovy=110,
                )
            for item in [name, arm.flange] if idx == 5 else [name]:
                file = (
                    next(
                        x
                        for x in geometry.model.findall("link")
                        if x.get("name") == item
                    )
                    .find("visual/geometry/mesh")
                    .get("filename")
                    .split("/")[-1]
                )
                key = file.split(".")[0]
                if i == 0:
                    meshpath = next(
                        x for x in assets.rglob(file) if "collision" not in x.parts
                    )
                    verts, faces = stl(meshpath)
                    put(
                        asset,
                        "mesh",
                        name=key,
                        vertex=fmt(verts),
                        face=" ".join(map(str, faces.flatten())),
                        inertia="shell",
                    )
                    put(asset, "mesh", name=key + "_safety", vertex=fmt(arm.mesh[item]))
                color = ".84 .87 .91 1" if idx in [0, 1, 2, 4] else ".23 .27 .32 1"
                if idx >= 6:
                    color = ".09 .14 .18 1"
                if item == arm.flange:
                    color = ".35 .52 .66 1" if not i else ".86 .45 .22 1"
                put(
                    node,
                    "geom",
                    name=item + "_visual",
                    type="mesh",
                    mesh=key,
                    rgba=color,
                    contype=0,
                    conaffinity=0,
                    group=1,
                )
                put(
                    node,
                    "geom",
                    name=item + "_collision",
                    type="mesh",
                    mesh=key + "_safety",
                    rgba="0 0 0 0",
                    group=3,
                )
    initial = read(snap("c293f867") / "run19.json")["scene"]
    final = read(D / "65_1219离线_新布局.json")["scene"]
    for name, o in initial.items():
        x, y = o["center"]
        u, v = o["axis"]
        theta = math.atan2(v, u)
        l, w, h = o["dims"]
        if name == "roof":
            x, y = final[name]["center"]
            l, w, h = CAL["dims"]["roof"]
            theta = math.atan2(*final[name]["axis"][::-1])
        body = put(
            world,
            "body",
            name=name,
            pos=fmt([x, y, 0.75280806 + h / 2]),
            euler=fmt([0, 0, theta]),
        )
        put(body, "freejoint", name=name + "_free")
        put(
            body,
            "inertial",
            pos="0 0 0",
            mass=0.24 if name == "long" else 0.08,
            diaginertia=".001 .001 .001",
        )
        if name == "roof":
            put(
                asset,
                "mesh",
                name="wedge",
                vertex=fmt(
                    [[j * l / 2, k * w / 2, -h / 2] for j in (-1, 1) for k in (-1, 1)]
                    + [[j * l / 2, 0, h / 2] for j in (-1, 1)]
                ),
            )
            put(
                body,
                "geom",
                name="roof_geom",
                type="mesh",
                mesh="wedge",
                rgba=".08 .49 .31 1",
            )
        else:
            put(
                body,
                "geom",
                name=name + "_geom",
                type="box",
                size=fmt([l / 2, w / 2, h / 2]),
                rgba=".87 .67 .43 1" if "base" in name else ".86 .71 .52 1",
            )
            for f in [-0.25, 0.19]:
                put(
                    body,
                    "geom",
                    type="box",
                    size=fmt([l * 0.455, 0.00042, 0.00012]),
                    pos=fmt([0, w * f, h / 2 + 0.00011]),
                    rgba=".64 .42 .21 1",
                    contype=0,
                    conaffinity=0,
                )
    ET.indent(root)
    ET.ElementTree(root).write(P / "scene.xml", encoding="utf8")
    return mj.MjModel.from_xml_path(str(P / "scene.xml"))


if __name__ == "__main__":
    m = scene()
    print(m.nq, m.ngeom)
