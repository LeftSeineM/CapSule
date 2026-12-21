"""Read archived evidence only. Run from the project workspace or this directory."""

from pathlib import Path
import sys, os, json

import numpy as np

D = Path(__file__).resolve().parent
W = D.parents[1]
os.chdir(W)
sys.path[:0] = [
    str(D),
    str(W / ".tmp/cap_cv"),
    str(W / ".tmp"),
    str(W / ".tmp/sdk-tower"),
]
from robot import fk

from tower_clearance import mesh, arm_models, screen


OUT = D / "65_1219离线_"


def write(suffix, x):
    Path(str(OUT) + suffix).write_text(
        json.dumps(
            x, ensure_ascii=False, indent=2, default=lambda v: np.asarray(v).tolist()
        ),
        encoding="utf8",
    )


def points(q):
    return np.array([fk(i, x[:6])[0] for i, x in enumerate(q)])


from tower_clearance import geometry
from robot import basis, solve

data = json.loads(Path(str(OUT) + "新布局.json").read_bytes())
scene = data["scene"]
long = scene["long"]
floor = long["support_z"]
axis = np.array(long["axis"])
normal = np.array([axis[1], -axis[0]])
center = np.array(long["center"])
goal = np.mean([scene[k]["center"] for k in ["left_base", "right_base"]], axis=0)
arms = arm_models()


def candidate(h, span, bias, tilt):
    routes = []
    for i, sign in enumerate([1, -1]):
        offset = axis * sign * span / 2000
        a = np.r_[-sign * axis, 0.0]
        direction = np.sin(np.deg2rad(tilt)) * a + [bias, 0, -np.cos(np.deg2rad(tilt))]
        direction /= np.linalg.norm(direction)
        R = basis(direction, np.cross([0, 0, 1], a))
        src = np.r_[center + offset, floor + h / 1000]
        seed = np.array([0.0, 2.35, -2.05, 1.2, 0.0, 1.25])
        path = []
        for xyz in [
            src - 0.1 * direction,
            src - 0.04 * direction,
            src,
            src + [0.0, 0.0, 0.046],
        ]:
            seed = solve(i, xyz, R, seed)
            path.append(seed)
        routes.append(path)
    q = np.stack(routes, axis=1)
    env = dict(floor=floor, objects=scene)
    g = data["grips"]
    app = screen(arms, q[:3], np.tile(g, (3, 1)), env, set())
    close = screen(arms, q[[2, 2]], np.array([g, [0.425, 0.425]]), env, {"long"})
    lift = screen(arms, q[2:4], np.full((2, 2), 0.486), env, {"long"})
    # At the nominal measured holding aperture, check vertical finger overlap.
    depth = []
    for arm, x in zip(arms, q[2]):
        _, links = arm.fk(x, 0.486)
        for k in arm.links[-2:]:
            v = geometry.pt(links[k], arm.mesh[k])
            depth.append(1000 * (floor + 0.020 - v[:, 2].min()))
    # Sensitivity: apply each independently measured observation bias in the normal direction.
    errors = {}
    for key in ["head_offset_mm", "wrist_offset_mm"]:
        deviations = [data["poses"][side][key] for side in ["left", "right"]]
        intersections = []
        for i, arm in enumerate(arms):
            m = mesh(arm, q[2, i], g[i])
            region = m[m[:, 2] < floor + 0.026]
            transverse = (region[:, :2] - center) @ normal * 1000 + deviations[i]
            intersections.append(
                float(min(abs(transverse)) - 39) if len(region) else None
            )
        errors[key] = intersections
    return dict(
        tilt=tilt,
        h=h,
        span=span,
        bias=bias,
        min_floor_mm=min(x["min_floor_mm"] for x in [app, close, lift]),
        min_overlap_mm=min(depth),
        nominal_conflicts=[x["conflicts"] for x in [app, close, lift]],
        offset_gap_mm=errors,
    )


rows = []
for args in [
    (13, 240, 0.15, 24),
    (21, 138, 0.0, 27),
    (13, 192, 0.0, 27),
    (15, 192, 0.0, 27),
    (17, 192, 0.0, 27),
    (15, 192, 0.15, 27),
    (15, 240, 0.0, 27),
    (15, 156, 0.0, 27),
]:
    try:
        r = candidate(*args)
    except ValueError as e:
        r = dict(parameters=args, error=str(e))
    rows.append(r)
    print(r)
write("几何对照.json", rows)
