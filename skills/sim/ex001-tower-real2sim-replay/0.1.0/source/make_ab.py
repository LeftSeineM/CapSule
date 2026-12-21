"""Synthetic offline comparison. Only the Isaac inputs in isolated simulation runs."""

from build import *
from robot import basis, solve
from client import paired_trajectory
from tower_clearance import screen
from time import perf_counter
import shutil

C = P / "isaac"
O = P / "ab"
O.mkdir(exist_ok=True)
for name in ["rig.py", "calibration.json", "layout.json", "station.py"]:
    shutil.copy2(C / name, O / name)
sc = read(D / "65_1219离线_新布局.json")["scene"]
b = sc["long"]
f = b["support_z"]
pos = np.array(b["center"])
axis = np.array(b["axis"])
arms = arm_models()


def inputs(h):
    start = perf_counter()
    route = []
    for i, sign in enumerate([1, -1]):
        along = np.r_[-sign * axis, 0.0]
        angle = np.deg2rad(27)
        R = basis(
            np.sin(angle) * along + [0, 0, -np.cos(angle)], np.cross([0, 0, 1], along)
        )
        point = np.r_[pos + sign * 0.096 * axis, f + h / 1000]
        path = []
        seed = np.array([0, 2.35, -2.05, 1.2, 0, 1.25 * sign])
        for xyz in [
            point - 0.10 * R[:, 0],
            point - 0.04 * R[:, 0],
            point,
            point + [0, 0, 0.046],
        ]:
            seed = solve(i, xyz, R, seed)
            path.append(seed)
        route.append(path)
    r = np.stack(route, axis=1)
    checks = []
    for seq, g, exclude in [
        (r[:3], [0.76] * 3, set()),
        (r[[2, 2]], [0.76, 0.425], {"long"}),
        (r[2:], [0.486, 0.486], {"long"}),
    ]:
        check = screen(
            arms, seq, np.array([[v, v] for v in g]), dict(floor=f, objects=sc), exclude
        )
        assert not check["conflicts"], check
        checks.append(check)
    segments = []

    def blend(n):
        x = np.linspace(0, 1, n, endpoint=False)[:, None, None]
        return x * x * (3.0 - 2 * x)

    def packet(v, g):
        j = (np.broadcast_to(g, (len(v),)) - 0.13) * 0.5
        return np.concatenate(
            [v, np.tile(np.stack([j, -j], axis=1)[:, None], (1, 2, 1))], axis=2
        ).reshape(-1, 16)

    def move(a, b, seconds, op1, op2, paired=False):
        u = blend(round(seconds * 250))
        if paired:
            arr = paired_trajectory(r[a], r[b], [op1, op1], u[:, 0, 0])[:, :12].reshape(
                -1, 2, 6
            )
        else:
            arr = r[a] + u * (r[b] - r[a])
        segments.append(packet(arr, op1 + u[:, 0, 0] * (op2 - op1)))

    move(0, 0, 0.5, 0.76, 0.76)
    move(0, 1, 1.4, 0.76, 0.76)
    move(1, 2, 1.2, 0.76, 0.76)
    move(2, 2, 0.5, 0.76, 0.76)
    move(2, 2, 0.85, 0.76, 0.425)
    move(2, 2, 0.55, 0.425, 0.425)
    move(2, 3, 1.2, 0.425, 0.425, True)
    move(3, 3, 1.5, 0.425, 0.425)
    move(3, 2, 1.2, 0.425, 0.425, True)
    move(2, 2, 0.8, 0.425, 0.76)
    move(2, 0, 1.8, 0.76, 0.76)
    move(0, 0, 0.5, 0.76, 0.76)
    np.savez_compressed(
        O / f"case{h}.npz", q=np.vstack(segments), counts=[len(a) for a in segments]
    )
    return dict(
        height_mm=h,
        span_mm=192,
        angle_deg=27,
        prechecks=checks,
        compute_s=perf_counter() - start,
    )


reports = [inputs(h) for h in [21, 15]]
(O / "design.json").write_text(json.dumps(reports, indent=2, default=str))
print(reports)
replay = (
    (C / "replay.py")
    .read_text()
    .replace(
        "a=np.load(P/'input.npz')",
        "h=int(os.environ['TEST_HEIGHT']);a=np.load(P/f'case{h}.npz')",
    )
    .replace("import time,json", "import time,json,os")
    .replace(
        "packet=exposure(ctx,cams,current.reshape(2,8),1)",
        "packet=exposure(ctx,cams,current.reshape(2,8),1)\n            if k in (100,850,1200,1700,1850,3025):np.savez_compressed(run/f'obs{k}.npz',**packet)",
    )
    .replace("ARCHIVE {sid+1:02d}/11", "OFFLINE H{h}    {sid+1:02d}/12")
)
(O / "replay.py").write_text(replay, encoding="utf8")
launch = (C / "launch.sbatch").read_text().replace(
    'export RUN_DIR="$PWD/output"',
    'for TEST_HEIGHT in 21 15; do\nexport TEST_HEIGHT\nexport RUN_DIR="$PWD/output$TEST_HEIGHT"',
) + "\ndone\n"
(O / "launch.sbatch").write_bytes(launch.encode())
