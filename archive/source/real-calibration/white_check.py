"""Read-only white-table repeatability. Missing force and protection evidence stays missing."""

from datasets import *
from tower_support import board_surface
from tower_perception import depth_geometry
import subprocess, shutil

source = W / ".tmp/height65_dec19/white_calibration_1219"


def package():
    f = ROOT / "white65.zip"
    if not f.exists():
        with zipfile.ZipFile(f, "x", compression=zipfile.ZIP_STORED) as z:
            for k in sorted(source.iterdir()):
                if k.suffix in (".json", ".jsonl", ".bin", ".mjpg", ".jpg"):
                    z.write(k, k.name)
    return zipfile.ZipFile(f)


def plane(depth):
    geom = depth_geometry(depth)
    xyz = geom.origin + geom.rays * depth[:, :, None]
    m = (
        (depth > 0)
        & (xyz[:, :, 0] > 405)
        & (xyz[:, :, 0] < 830)
        & (abs(xyz[:, :, 1]) < 270)
        & (abs(xyz[:, :, 2] - 753) < 10)
    )
    x = xyz[m]
    A = np.c_[(x[:, :2] - [600, 0]) / 100, np.ones(len(x))]
    keep = np.ones(len(A), bool)
    for _ in range(4):
        par = np.linalg.lstsq(A[keep], x[keep, 2], rcond=None)[0]
        err = x[:, 2] - A @ par
        keep = abs(err) < 4
    return dict(
        center_mm=par[2],
        slope_mm_per_100=par[:2],
        inliers=keep.sum(),
        p95_inlier_mm=np.percentile(abs(err[keep]), 95),
        valid_fraction=m.sum() / depth.size,
    )


def displacement(i0, i1, pts):
    opt = dict(
        winSize=(21, 21),
        maxLevel=3,
        criteria=(cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 40, 0.01),
    )
    fwd, visible, _ = cv2.calcOpticalFlowPyrLK(i0, i1, np.float32(pts), None, **opt)
    rev, match, _ = cv2.calcOpticalFlowPyrLK(i1, i0, fwd, None, **opt)
    keep = (
        (visible.ravel() > 0)
        & (match.ravel() > 0)
        & (np.linalg.norm(rev - pts, axis=1) < 0.6)
    )
    shift = (fwd - pts)[keep]
    if len(shift) == 0:
        return dict(count=0)
    return dict(
        count=int(keep.sum()),
        median_delta_px=np.median(shift, axis=0),
        median_norm_px=np.median(np.linalg.norm(shift, axis=1)),
        p95_px=np.percentile(np.linalg.norm(shift, axis=1), 95),
    )


def assess85():
    name = "run85-20261219-045357-"

    def gray(k):
        return cv2.cvtColor(
            rgb((S85 / (name + str(k) + "head.jpg")).read_bytes()), cv2.COLOR_BGR2GRAY
        )

    src = gray(1)
    out = {}
    for label, coords in [
        ("left_housing", [[177, 304], [223, 280], [304, 296], [297, 359], [225, 363]]),
        ("static_board", [[440, 471], [892, 451], [889, 646], [446, 658]]),
        ("right_inactive", [[1018, 388], [1230, 464], [1215, 651], [1100, 514]]),
    ]:
        m = np.zeros_like(src)
        cv2.fillConvexPoly(m, np.int32(coords), 255)
        features = cv2.goodFeaturesToTrack(src, 120, 0.006, 5, mask=m).reshape(-1, 2)
        out[label] = {str(k): displacement(src, gray(k), features) for k in [0, 2, 4]}
    return out


def run():
    white = []
    with package() as z, zipfile.ZipFile(T / "65_1219交叉测高_证据.zip") as past:
        r = json.loads(z.read("records.json"))["records"]
        rep = r[-1]
        assert rep["stopped"] and not rep["errors"]
        for n, v in rep["sha256"].items():
            assert hashlib.sha256(z.read(n)).hexdigest() == v
        assert r[0]["serial"] == "CONFIGURE_DEVICE_SERIAL"
        d = r[1]["recording"]["diagnostics"]
        ref = json.loads(past.read("reference.json"))["scene"]["long"]
        j0, f0 = list(captures("initial"))[-1]
        gray = lambda img: cv2.cvtColor(rgb(img), cv2.COLOR_BGR2GRAY)
        marks = load(ROOT / "landmarks.json")
        pts = np.float32(
            [w[1] for w in [*marks["train"].values(), *marks["test"].values()]]
        )
        for e in r[2:-2]:
            raw = {k: z.read(m["file"]) for k, m in e["frames"].items()}
            for k, b in raw.items():
                assert hashlib.sha256(b).hexdigest() == e["frames"][k]["sha256"]
            skew = np.ptp([v["stamp_s"] for v in e["frames"].values()])
            dep = decode_depth(raw["depth"])
            white.append(
                dict(
                    skew_s=skew,
                    use_for_multiple_cameras=bool(skew <= 0.15),
                    head_depth_skew_s=abs(
                        e["frames"]["head"]["stamp_s"] - e["frames"]["depth"]["stamp_s"]
                    ),
                    plane=plane(dep),
                    arm_delta_rad=np.max(
                        abs(np.subtract(e["state_before"]["q"], e["state"]["q"]))
                    ),
                    board=board_surface(dep, ref, ref["dims"]),
                    initial_to_new=displacement(
                        gray(f0["head"]), gray(raw["head"]), pts
                    ),
                )
            )
        (ROOT / "white65.jpg").write_bytes(raw["head"])
        if not (ROOT / "white65.mp4").exists():
            rawframes = {}
            for k in ["head", "left", "right"]:
                data = z.read(k + ".mjpg")
                idx = list(map(json.loads, z.read(k + ".jsonl").splitlines()))
                rawframes[k] = ([x[1] for x in idx], data, idx)
            start = max(a[0][0] for a in rawframes.values())
            end = min(a[0][-1] for a in rawframes.values())
            with subprocess.Popen(
                [
                    "ffmpeg",
                    "-loglevel",
                    "error",
                    "-f",
                    "rawvideo",
                    "-pix_fmt",
                    "bgr24",
                    "-s",
                    "960x900",
                    "-r",
                    "15",
                    "-i",
                    "-",
                    "-c:v",
                    "libx264",
                    "-pix_fmt",
                    "yuv420p",
                    "-movflags",
                    "+faststart",
                    str(ROOT / "white65.mp4"),
                ],
                stdin=subprocess.PIPE,
            ) as ff:
                for t in np.arange(start, end, 1 / 15):
                    views = []
                    for k, (ts, buf, idx) in rawframes.items():
                        _, _, _, off, n = idx[int(np.argmin(abs(np.array(ts) - t)))]
                        views.append(
                            cv2.resize(
                                rgb(buf[off : off + n]),
                                (960, 540) if k == "head" else (480, 360),
                            )
                        )
                    ff.stdin.write(
                        np.vstack((views[0], np.hstack(views[1:]))).tobytes()
                    )
                ff.stdin.close()
                if ff.wait():
                    raise RuntimeError("video error")
    result = dict(
        serial=r[0]["serial"],
        recording=rep,
        table="white",
        motion_submitted=False,
        home_by="user reports separate window",
        last=e["state"],
        summary=white,
        device_health={
            k: d.get(k)
            for k in [
                "left_error",
                "right_error",
                "head",
                "mode",
                "sdk_version",
                "joint_fields",
            ]
        },
        effort_to_torque_verified=False,
        effort_unit=None,
        payload_kg=None,
        manual_landmark_flow85=assess85(),
    )
    save(ROOT / "white_check.json", result)
    print(
        [
            (
                round(x["skew_s"], 3),
                round(x["plane"]["center_mm"], 3),
                round(x["board"]["center"][2] * 1000, 3),
                round(x["initial_to_new"]["median_norm_px"], 3),
            )
            for x in white
        ]
    )
    print(result["manual_landmark_flow85"])


if __name__ == "__main__":
    run()
