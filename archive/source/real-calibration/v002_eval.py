"""65 white-table experiment. Only past immutable SDK frames. No motion."""

from datasets import *
from markerless import wood_mask, vertices, silhouette, initial_scene
from markerless_station import solve_snapshot
from replay_localization65 import positions
from scipy.optimize import linear_sum_assignment, least_squares
from scipy.ndimage import map_coordinates
from tower_support import board_surface
from white_check import plane, displacement
from threadpoolctl import threadpool_limits
from time import perf_counter

SN = "CONFIGURE_DEVICE_SERIAL"
CAM = "right"


class Series:
    def __init__(self):
        self.pack = zipfile.ZipFile(ROOT / "v002_samples.zip")

    def read(self, key):
        return json.loads(self.pack.read(key))

    def measurements(self, phase):
        result = []
        for r in self.read(phase + "/records.json")["records"]:
            f = {
                k: self.pack.read(phase + "/" + v["file"])
                for k, v in r["frames"].items()
            }
            if not all(
                hashlib.sha256(f[k]).hexdigest() == m["sha256"]
                for k, m in r["frames"].items()
            ):
                raise ValueError("frame hash")
            if (
                r.get("errors")
                or not r["recording"]["healthy"]
                or r["session"] != self.read("owner.json")["session"]
            ):
                raise ValueError("session or observation")
            result.append((r, f))
        return result


def components(im):
    mask = wood_mask(im)
    n, labels, stats, centers = cv2.connectedComponentsWithStats(mask)
    # Separate visible silhouettes. Reject regions intersecting frame border.
    valid = [
        i
        for i, (x, y, w, h, a) in enumerate(stats)
        if i and x > 0 and y > 0 and x + w < 640 and y + h < 480 and a > 290
    ]
    return labels, stats, centers, valid


def features(im, cam, scene):
    labels, stats, centers, ids = components(im)
    # Only the two positive-Y posts serve as references in this home-region branch.
    # The board, its distinctive knot, the green piece, and the table hole are withheld.
    objects = sorted(
        [
            (key, m)
            for key, m in scene.items()
            if m["kind"] == "post" and m["center"][1] > 0
        ],
        key=lambda z: -z[1]["center"][1],
    )
    if len(objects) != 2 or len(ids) < 2:
        raise ValueError("unseen reference")
    inputs = []
    costs = []
    for key, obj in objects:
        xyz = silhouette(vertices(obj), cam)
        if xyz is None:
            raise ValueError("out of view")
        uv = native_pixels(cam, xyz, CAM)
        area = cv2.contourArea(cv2.convexHull(uv.astype("f")))
        inputs.append((key, xyz))
        costs.append(
            [
                np.linalg.norm(centers[i] - uv.mean(0))
                + 18 * abs(np.log(stats[i, 4] / area))
                for i in ids
            ]
        )
    cost = np.array(costs)
    # Evaluate the two assignments jointly, not a nearest-union edge per pixel.
    candidates = sorted(
        (cost[0, i] + cost[1, j], i, j)
        for i in range(len(ids))
        for j in range(len(ids))
        if i != j
    )
    v, x, y = candidates[0]
    if v > 95 or candidates[1][0] - v < 10:
        raise ValueError("ambiguous instance assignment")
    assigned = []
    for h, i in enumerate((ids[x], ids[y])):
        instance = (labels == i).astype("uint8")
        gap = cv2.distanceTransform(
            1 - instance, cv2.DIST_L2, 5
        ) - cv2.distanceTransform(instance, cv2.DIST_L2, 5)
        key, xyz = inputs[h]
        assigned.append((key, xyz, cv2.GaussianBlur(gap, (5, 5), 1.1), centers[i]))
    return assigned, ids, labels, centers, candidates[1][0] - v


def instance_fit(im, cam, scene):
    match, _, _, _, margin = features(im, cam, scene)

    # 3-DOF orientation candidate only; optical center is frozen.
    def projection(d):
        return cam.updated(np.r_[np.zeros(3), d])

    def error(d):
        c = projection(d)
        return [
            map_coordinates(
                field, native_pixels(c, xyz, CAM)[:, ::-1].T, order=1, mode="nearest"
            )
            for _, xyz, field, _ in match
        ]

    def residual(d):
        return np.r_[np.concatenate(error(d)), 25 * d]

    initial = np.zeros(3)
    for cutoff in (10.0, 2.0):
        opt = least_squares(
            residual,
            initial,
            jac="3-point",
            loss="soft_l1",
            f_scale=cutoff,
            bounds=(-0.16, 0.16),
        )
        initial = opt.x
    d = opt.x
    E = error(d)
    medians = [float(np.median(abs(e))) for e in E]
    jac = opt.jac[:-3]
    sv = np.linalg.svd(jac, compute_uv=False)
    if (
        not opt.success
        or max(medians) > 4
        or max(abs(d)) > 0.15
        or sv[-1] < 1e-6
        or sv[0] / sv[-1] > 100
    ):
        raise ValueError("degenerate instance fit")
    return projection(d), dict(
        rotation_rad=d,
        median_px=medians,
        assignment_separation=margin,
        condition=sv[0] / sv[-1],
        instances=[dict(name=k, centroid=xy) for k, _, _, xy in match],
    )


def circle_center(im, lo, hi):
    x, y = lo
    u, v = hi
    crop = im[y:v, x:u]
    gray = cv2.cvtColor(crop, cv2.COLOR_BGR2GRAY)
    # Dark ellipse bounded by a bright desk. Avoid black gripper regions touching the crop.
    contours, _ = cv2.findContours(
        (gray < 100).astype("uint8"), cv2.RETR_EXTERNAL, cv2.CHAIN_APPROX_NONE
    )
    keep = []
    for c in contours:
        if len(c) < 8:
            continue
        a, b, w, h = cv2.boundingRect(c)
        if (
            min(a, b) < 2
            or a + w >= u - x - 1
            or b + h >= v - y - 1
            or min(w, h) < 10
            or w * h < 200
        ):
            continue
        if cv2.contourArea(c) / (w * h) < 0.48:
            continue
        keep.append(np.array(cv2.fitEllipse(c)[0]) + [x, y])
    if len(keep) != 1:
        return None
    return keep[0]


def knot(im, head_image=False):
    # Independent post-hoc diagnostic ROI. No pixel from this ROI serves as a correspondence.
    if head_image:
        x, y, u, v = 452, 536, 482, 568
    else:
        x, y, u, v = 20, 352, 103, 423
    crop = im[y:v, x:u].astype("f")
    b, g, r = crop.transpose(2, 0, 1)
    score = cv2.GaussianBlur(r - b, (3, 3), 0.7)
    gray = crop.mean(2)
    contrast = cv2.GaussianBlur(gray, (21, 21), 5) - cv2.GaussianBlur(gray, (3, 3), 0.7)
    good = (score > 21) & (gray > 55) & (gray < 191)
    vals = np.where(good, contrast, -1)
    i, j = np.unravel_index(vals.argmax(), vals.shape)
    if vals[i, j] < 9:
        return None
    return np.array([x + j, y + i], float)


def projected_reference(hpix, z):
    return head.plane(
        rays_from_pixels(np.array([hpix]), K0, D0, False), [0, 0, 1], [0, 0, z]
    )[0]


def run():
    z = Series()
    fixed = z.measurements("fixed")
    first, ff = fixed[0]
    scene = initial_scene(first, ff)
    h0 = rgb(ff["head"])
    floor = np.median([o["support_z"] for o in scene.values()])
    b = next(v for v in scene.values() if v["kind"] == "long")
    plane0 = board_surface(decode_depth(ff["depth"]), b, b["dims"])
    uvh = knot(h0, True)
    hole0 = circle_center(h0, (997, 300), (1080, 370))
    kp = projected_reference(uvh, plane0["center"][2])
    hp = projected_reference(hole0, floor)
    print("head test pixels", uvh, hole0, "world", kp, hp)
    outputs = []
    ref = dict(session=first["session"], objects=scene)
    old = zipfile.ZipFile(ROOT / "white65.zip")
    prev = json.loads(old.read("records.json"))["records"]
    oldcam = []
    for rec in prev[2:-2]:
        if np.ptp([a["stamp_s"] for a in rec["frames"].values()]) > 0.15:
            continue
        imgs = {k: old.read(v["file"]) for k, v in rec["frames"].items()}
        state = positions(rec["state"])
        cam = wrist(state, CAM)
        try:
            oldcam.append(
                instance_fit(rgb(imgs[CAM]), cam, initial_scene(rec, imgs))[1][
                    "rotation_rad"
                ]
            )
        except ValueError:
            continue
    frozen = np.median(oldcam, axis=0) if oldcam else None
    print("previous", len(oldcam), frozen)
    for phase in ["fixed", "right_view", "right_check", "before_home", "home"]:
        for i, (record, f) in enumerate(z.measurements(phase)):
            t = perf_counter()
            im = rgb(f[CAM])
            cam = wrist(record["state"]["positions"], CAM)
            r = dict(
                phase=phase,
                i=i,
                synchronized=np.ptp([d["stamp_s"] for d in record["frames"].values()]),
                joint_time=None,
            )
            try:
                solve_snapshot(record, f, ref, CAM, SN)
                r["v001"] = "fit"
            except ValueError as exc:
                r["v001"] = str(exc)
            models = {"factory": cam}
            if frozen is not None:
                models["reuse"] = cam.updated(np.r_[np.zeros(3), frozen])
            try:
                models["local"], r["fit"] = instance_fit(im, cam, scene)
            except ValueError as err:
                r["reject"] = str(err)
            tests = {
                "knot": (knot(im), kp),
                "hole": (circle_center(im, (459, 282), (512, 339)), hp),
            }
            for k, (observed, target) in tests.items():
                r[k] = dict(observed=observed, error={})
                for mode, c in models.items():
                    pred = native_pixels(c, target[None], CAM)[0]
                    if observed is not None:
                        r[k]["error"][mode] = np.linalg.norm(pred - observed)
                    r[k][mode] = pred
            r["processing_s"] = perf_counter() - t
            outputs.append(r)
            if i == 0:
                print(
                    phase,
                    r["v001"],
                    r.get("reject", "ok"),
                    r.get("fit", {}).get("rotation_rad"),
                    [(k, r[k]["observed"], r[k]["error"]) for k in tests],
                )
    save(
        ROOT / "v002_instances.json",
        dict(
            previous_session=prev[0]["session"],
            new_session=first["session"],
            scene=scene,
            head_pixels=dict(knot=uvh, hole=hole0),
            reference_xyz_m=dict(knot=kp, hole=hp),
            previous_correction=frozen,
            rows=outputs,
        ),
    )


if __name__ == "__main__":
    with threadpool_limits(limits=1):
        run()
