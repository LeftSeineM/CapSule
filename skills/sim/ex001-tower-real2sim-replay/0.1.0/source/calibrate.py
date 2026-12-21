"""Archive-only diagnostic. Compare projections on a held-out descent."""

from report import *
from pixels import table


def center(im, th):
    gray = cv2.cvtColor(im, cv2.COLOR_RGB2GRAY)
    samples = []
    for y in range(214, 252, 2):
        line = gray[y - 2 : y + 3].mean(axis=0)
        left = np.where(line[50:175] < th)[0]
        right = np.where(line[310:430] < th)[0]
        if len(left) and len(right):
            samples.append([50 + left[-1], 310 + right[0]])
    if not samples:
        raise ValueError("finger not detected")
    return np.median(samples, axis=0)


for r in table:
    j = r["phase"] - 1
    i = ["left", "right"].index(r["side"])
    im = remap(
        np.array(
            Image.open(snap(timeline[j]["id"]) / (r["side"] + ".jpg")).resize(
                (480, 360)
            )
        ),
        i,
    )
    sm = loadshot(P / "isaac/output/replay.mp4", r["time"])[i + 1]
    r["real_jaws"] = center(im, 65).tolist()
    r["sim_jaws"] = center(sm, 105).tolist()
    r["jaw_center_diff"] = float(np.mean(r["real_jaws"]) - np.mean(r["sim_jaws"]))
    r["relative_delta"] = r["delta_px"] - r["jaw_center_diff"]
    r["threshold_spread"] = np.ptp(
        [np.mean(center(im, 65 + a)) - np.mean(center(sm, 105 + a)) for a in [-8, 0, 8]]
    )
    print(
        r["phase"],
        r["side"],
        r["real_jaws"],
        r["sim_jaws"],
        r["jaw_center_diff"],
        r["relative_delta"],
        r["threshold_spread"],
    )
summary = {}
for side in ["left", "right"]:
    train = [r for r in table if r["side"] == side and r["phase"] <= 5]
    test = [r for r in table if r["side"] == side and r["phase"] >= 6]
    ratio = np.median([r["delta_px"] / r["sim"][3] for r in train])
    for r in test:
        r["residual_px"] = r["delta_px"] - ratio * r["sim"][3]
    summary[side] = dict(
        ratio=ratio,
        test_mean_abs_px=np.mean([abs(r["delta_px"]) for r in test]),
        test_residual_mean_abs_px=np.mean([abs(r["residual_px"]) for r in test]),
    )
print(summary)
(D / "65_Real2Sim_像素核验.json").write_text(
    json.dumps(dict(summary=summary, measurements=table), indent=2)
)
