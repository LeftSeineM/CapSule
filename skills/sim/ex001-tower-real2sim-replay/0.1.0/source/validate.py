"""Across-session check using saved wrist frames and known board geometry, no live inputs."""

from build import *
import cv2
from tower_perception import Wrist
from PIL import Image


# Evaluate the same ROI as the GPU comparison, and use nominal frame-specific board pose.
def measure(im, th):
    red = im[:, :, 0].astype(float) - im[:, :, 2].astype(float)
    rows = []
    for y in range(110, 166, 3):
        wood = (red[y - 2 : y + 3].mean(axis=0) > th).astype(np.uint8)
        mask = cv2.morphologyEx(
            wood[None, :], cv2.MORPH_CLOSE, np.ones((1, 6), np.uint8)
        )
        v = np.diff(np.r_[0, mask[0].astype(int), 0])
        options = [
            (a, b)
            for a, b in zip(np.where(v == 1)[0], np.where(v == -1)[0])
            if 48 <= b - a <= 166 and abs((a + b) * 0.5 - 240) < 100
        ]
        if options:
            rows.append(min(options, key=lambda p: abs(sum(p) * 0.5 - 240)))
    if len(rows) < 12:
        return
    a = np.array(rows)
    return np.median(a.mean(1)), np.median(a[:, 1] - a[:, 0])


def project(i, im, joints, board):
    side = ["left", "right"][i]
    cam = Wrist((im, joints), side)
    k = cam.k.copy()
    k[:2] *= 0.75
    pin = k.copy()
    pin[0, 0] = pin[1, 1] = (k[0, 0] + k[1, 1]) / 2
    pin[:2, 2] = [240, 180]
    a, b = cv2.fisheye.initUndistortRectifyMap(
        k, cam.dist, np.eye(3), pin, (480, 360), cv2.CV_32FC1
    )
    photo = cv2.remap(
        cv2.resize(im, (480, 360), interpolation=cv2.INTER_AREA), a, b, cv2.INTER_LINEAR
    )
    v = measure(photo, 13)
    if not v:
        return
    axis = np.array(board["axis"])
    norm = np.array([axis[1], -axis[0]])
    uv = []
    for sign in [-1, 1]:
        xy = np.array(board["center"]) + sign * norm * 0.033
        line = np.column_stack(
            [
                xy + np.array([[-0.188], [0.188]]) * axis,
                np.full(2, board["support_z"] + 0.020),
            ]
        )
        local = (line - cam.eye) @ cam.rot
        proj = local @ pin.T
        proj = proj[:, :2] / proj[:, 2:]
        px = np.interp(
            np.arange(110, 166, 3),
            *proj[np.argsort(proj[:, 1])][:, ::-1].T,
            left=np.nan,
            right=np.nan,
        )
        uv.append(px)
    u = np.array(uv)
    if not np.all(np.isfinite(u)):
        return
    return np.array([*v, np.mean(u), np.median(abs(u[0] - u[1]))])


rows = []
for n, sceneid in enumerate(["05f77833", "3c609e4d", "94c874eb"], 1):
    board = read(snap(sceneid) / "board_plan.json")["scene"]["long"]
    events = read(P / f"track{n}.json")["events"]
    if n == 1:
        events = events[24:]
    for j, e in enumerate(events):
        for i, side in enumerate(["left", "right"]):
            im = np.array(Image.open(snap(e["id"]) / (side + ".jpg")))
            v = project(i, im, e["measure"]["positions"], board)
            if v is None:
                continue
            a, b, c, w = v
            if abs(b / w - 1) > 0.2:
                continue
            rows.append(
                dict(
                    track=n,
                    segment=j + 1,
                    side=side,
                    id=e["id"],
                    observed_x=a,
                    observed_width=b,
                    expected_x=c,
                    expected_width=w,
                    error_px=a - c,
                )
            )
summary = {}
for side in ["left", "right"]:
    train = [
        r
        for r in rows
        if r["track"] == 3 and 2 <= r["segment"] <= 5 and r["side"] == side
    ]
    ratio = np.median([r["error_px"] / r["expected_width"] for r in train])
    for r in rows:
        if r["side"] == side:
            r["residual_px"] = r["error_px"] - ratio * r["expected_width"]
    for n in [1, 2, 3]:
        hold = [
            r for r in rows if r["track"] == n and r["side"] == side and not r in train
        ]
        a = dict(
            n=len(hold),
            mae_px=np.mean([abs(r["error_px"]) for r in hold]),
            corrected_mae_px=np.mean([abs(r["residual_px"]) for r in hold]),
            ratio=ratio,
        )
        summary[str(n) + side] = a
        print(n, side, a)
print("included", len(rows))
(D / "65_Real2Sim_跨段验证.json").write_text(
    json.dumps(dict(summary=summary, rows=rows), indent=2, allow_nan=False)
)
