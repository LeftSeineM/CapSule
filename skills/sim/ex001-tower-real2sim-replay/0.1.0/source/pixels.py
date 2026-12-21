"""Diagnostic only: estimate registered board centers away from the pads."""

from report import *
from collections import Counter


def edges(im, th):
    im = im.astype(float)
    red = im[:, :, 0] - im[:, :, 2]
    xs = []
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
        if not options:
            continue
        a, b = min(options, key=lambda p: abs(sum(p) * 0.5 - 240))
        xs.append([a, b, (a + b) * 0.5, b - a])
    if len(xs) < 12:
        return None
    return np.median(xs, axis=0)


def loadpair(j):
    stamp = int(inp["counts"][: j + 1].sum()) * 0.004 - 0.23
    sim = loadshot(P / "isaac/output/replay.mp4", stamp)
    folder = snap(timeline[j]["id"])
    results = []
    for i, side in enumerate(["left", "right"]):
        real = remap(
            np.array(Image.open(folder / (side + ".jpg")).resize((480, 360))), i
        )
        est = []
        for threshold in [-3, 0, 3]:
            x = edges(real, 13 + threshold)
            y = edges(sim[i + 1], 26 + threshold)
            if x is not None and y is not None:
                est.append([*x, *y, x[2] - y[2]])
        if len(est) != 3:
            continue
        nom = est[1]
        results.append(
            dict(
                phase=j + 1,
                side=side,
                time=stamp,
                real=nom[:4],
                sim=nom[4:8],
                delta_px=nom[8],
                sensitivity_px=float(np.ptp(np.array(est)[:, -1])),
            )
        )
    return results


table = []
for j in range(1, 8):
    table += loadpair(j)
for r in table:
    print(
        r["phase"], r["side"], r["real"], r["sim"], r["delta_px"], r["sensitivity_px"]
    )
(D / "65_Real2Sim_板边.json").write_text(json.dumps(table, indent=2))
