"""Offline 65-only reference check. Raw camera JPEGs, 9x6 INNER corners.
Takes NO positions or FK and has no SDK dependency. An unmarked board has
180 degree axis ambiguity. Only distances, not signed motion, are compared.
"""

from datasets import *
from grid_study import grid, fitmask, optical, pixels
import argparse
from threadpoolctl import threadpool_limits


def detect(im, side):
    if side == "head":
        if im.shape[:2] != (720, 1280):
            raise ValueError("native head RGB required")
        K = K0
        gray = cv2.undistort(cv2.cvtColor(im, cv2.COLOR_BGR2GRAY), K, D0)
    else:
        if side not in ("left", "right") or im.shape[:2] != (480, 640):
            raise ValueError("native wrist frame required")
        k, d = lens(side)
        K = k.copy()
        K[:2, :2] *= 0.72
        gray = cv2.fisheye.undistortImage(
            cv2.cvtColor(im, cv2.COLOR_BGR2GRAY), k, d, Knew=K
        )
    ok, uv = cv2.findChessboardCornersSB(gray, (9, 6))
    if not ok:
        raise ValueError("9x6 grid not visible")
    return np.c_[uv.reshape(-1, 2), np.ones(54)] @ np.linalg.inv(K).T


def observe_image(im, side, pitch_mm):
    if im is None:
        raise ValueError("not a readable camera image")
    if not (np.isfinite(pitch_mm) and pitch_mm > 0):
        raise ValueError("positive pitch required")
    rays = detect(im, side)
    cam = optical(rays)
    plane = cam.plane(rays[~fitmask], [0, 0, 1], [0, 0, 0])
    scale = pitch_mm / 23.4
    test = np.linalg.norm(plane - grid[~fitmask], axis=1) * 1000 * scale
    reproj = np.linalg.norm(
        pixels(cam, rays[~fitmask], side) - native_pixels(cam, grid[~fitmask], side),
        axis=1,
    )
    return dict(
        side=side,
        grid_range_mm=np.linalg.norm(cam.origin - grid.mean(0)) * 1000 * scale,
        abs_height_mm=abs(cam.origin[2]) * 1000 * scale,
        heldout_median_mm=np.median(test),
        heldout_max_mm=max(test),
        heldout_median_px=np.median(reproj),
        scale_assumption_mm=pitch_mm,
        heldout_points=27,
    )


def run():
    grid_data = load(T / "65_棋盘共视角点.json")
    rows = []
    for entry in grid_data:
        if len(entry["views"]) < 3:
            continue
        for side in ["head", "left", "right"]:
            path = T / (entry["source"] + "_" + side + ".jpg")
            row = dict(source=path.name, sha256=digest(path), side=side)
            try:
                row.update(observe_image(rgb(path.read_bytes()), side, 23.4))
            except ValueError as exc:
                row["rejected"] = str(exc)
            rows.append(row)
    evidence = {}
    for s in ["head", "left", "right"]:
        a = [r for r in rows if r["side"] == s and "rejected" not in r]
        evidence[s] = dict(
            detections=len(a),
            median_px=metrics([r["heldout_median_px"] for r in a]),
            median_mm=metrics([r["heldout_median_mm"] for r in a]),
        )
    print({s: v["detections"] for s, v in evidence.items()})
    save(
        ROOT / "raw_grid.json",
        dict(summary=evidence, rows=rows, selected_on_prior_visibility=True),
    )


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--image", type=Path)
    parser.add_argument("--side", choices=("left", "right", "head"))
    parser.add_argument("--pitch-mm", type=float)
    args = parser.parse_args()
    with threadpool_limits(limits=1):
        if args.image:
            if args.side is None or args.pitch_mm is None:
                parser.error("supply --side and --pitch-mm")
            print(
                json.dumps(
                    observe_image(
                        rgb(args.image.read_bytes()), args.side, args.pitch_mm
                    )
                )
            )
        else:
            run()
