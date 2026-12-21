"""One-scene optical self-check on the white-table archives. Planning only."""

from markerless import *
from motion import SN65
from robot import LIMIT
from scipy.spatial.transform import Rotation
from itertools import combinations


def camera_J(cam, points, side):
    columns = []
    for dx in np.eye(6) * 0.0001:
        columns.append(
            (
                native_pixels(cam.updated(dx), points, side)
                - native_pixels(cam.updated(-dx), points, side)
            ).reshape(-1)
            / 0.2
        )
    return np.stack(columns, axis=1)


def spectrum(q):
    p, R = fk(0, q)
    J = []
    for d in np.eye(6) * 0.00001:
        pos, rot = fk(0, q + d)
        J.append(
            np.r_[(pos - p) / 0.3, Rotation.from_matrix(R.T @ rot).as_rotvec()]
            / 0.00001
        )
    return np.linalg.svd(np.array(J), compute_uv=False)


def rank_views(scene):
    data = load(T / "65_1219交叉视角_验证.json")
    target = np.array(data["nominal_right_tips"])
    out = []
    for i, v in enumerate(data["accepted"]):
        cam = Pose(v["left_eye"], v["cam_R"])
        path = np.array(v["path"])
        q = path[-1, 0]
        margin = min(np.min(q - LIMIT[0]), np.min(LIMIT[1] - q))
        singular = spectrum(q)[-1]
        blocks = []
        for name, obj in scene.items():
            xyz = vertices(obj)
            if np.min(cam.local(xyz)[:, 2]) < 0.04:
                continue
            pix = native_pixels(cam, xyz)
            vis = np.all((pix > [15, 15]) & (pix < [625, 465]), axis=1) & (
                (pix[:, 1] < 246) | ((pix[:, 0] > 215) & (pix[:, 0] < 424))
            )
            if vis.sum() >= 4:
                blocks.extend(xyz[vis][::2])
        if len(blocks) < 8:
            continue
        J = camera_J(cam, np.array(blocks), "left")
        # Nominal per-view calibration uncertainty proxy in mm/mrad; 3px observation scale.
        prior = np.diag([10, 10, 10, 50, 50, 50]) ** 2
        post = np.linalg.inv(np.linalg.inv(prior) + J.T @ J / 9)
        gain = (np.linalg.slogdet(prior)[1] - np.linalg.slogdet(post)[1]) * 0.5
        pred = camera_J(cam, target, "left")
        sigma = np.sqrt(np.max(np.diag(pred @ post @ pred.T)))
        travel = np.linalg.norm(q - path[0, 0])
        cost = 1 + travel + max(0.0, 0.12 - margin) * 5 + max(0.0, 0.10 - singular) * 5
        score = (
            gain * np.sin(np.radians(v["head_left_angle_deg"])) / (cost * (1 + sigma))
        )
        stop = [
            "live_path_scene_unverified",
            "cable_state_unknown",
            "independent_bounds_missing",
        ]
        if v["dry_check"]["conflicts"] or margin <= 0:
            stop.append("geometry")
        if i == 1:
            stop.append("historical_joint_rejection")
        out.append(
            dict(
                candidate=i,
                visible_corner_samples=len(blocks),
                nominal_entropy_gain=gain,
                joint_margin_rad=margin,
                min_scaled_singular=singular,
                expected_tip_sd_proxy_px=sigma,
                travel_rad=travel,
                research_score=score,
                blocked_by=stop,
                motion_authorized=False,
            )
        )
    return sorted(out, key=lambda r: r["research_score"], reverse=True)


def solve_snapshot(record, frames, reference, arm, serial):
    if serial != SN65 or arm not in ("left", "right"):
        raise ValueError("profile mismatch")
    if record.get("errors") or record["session"] != reference["session"]:
        raise ValueError("scene/session mismatch")
    stamps = []
    for k in ("head", "depth", "left", "right"):
        f = record["frames"][k]
        if hashlib.sha256(frames[k]).hexdigest() != f["sha256"]:
            raise ValueError("digest")
        stamps.append(f["stamp_s"])
    if not np.isfinite(stamps).all() or np.ptp(stamps) > 0.15:
        raise ValueError("sync")
    if (
        abs(record["state"]["lift_m"] - 0.50) > 0.004
        or abs(record["state"]["head_pitch_rad"] - 0.179474) > 0.003
        or abs(record["state"]["head_yaw_rad"]) > 0.003
    ):
        raise ValueError("configuration")
    p = wrist(record["state"]["positions"], arm)
    c, diag = outline_fit(rgb(frames[arm]), p, reference["objects"], arm)
    good = sum(
        m["median_px"] < 4 and m["fraction_within_4px"] > 0.60
        for m in diag["fit"].values()
    )
    if (
        not diag["solver_converged"]
        or good < 3
        or diag["condition"] >= 250
        or diag["bound_ratio"] >= 0.97
    ):
        raise ValueError("weak anchors")
    return c, diag


def run():
    first, raw = list(captures("initial"))[-1]
    ref = dict(session=first["session"], objects=initial_scene(first, raw))
    audit = load(T / "65_1219交叉测高_回执.json")
    assert audit["serial"] == SN65 and audit["session"] == ref["session"]
    res = dict(
        active_views=rank_views(ref["objects"]),
        observations={},
        motion_authorized=False,
        auto_update=False,
    )
    for name in ["view1", "view2", "view3"]:
        rows = list(captures(name))
        est = []
        for packet, frames in rows:
            try:
                cam, diag = solve_snapshot(packet, frames, ref, "left", SN65)
            except ValueError:
                continue
            est.append(cam.origin)
        state = audit["stages"][name]["receipt"]
        res["observations"][name] = dict(
            receipt=state.get("outcome", "rejected"),
            camera_centers_m=est,
            accepted=len(est),
            repeat_max_mm=(
                max(np.linalg.norm(x - y) * 1000 for x, y in combinations(est, 2))
                if len(est) >= 2
                else None
            ),
            training_eligible=False,
        )
    print(
        [(k, v["accepted"], v["repeat_max_mm"]) for k, v in res["observations"].items()]
    )
    print(
        [(s["candidate"], round(s["research_score"], 2)) for s in res["active_views"]]
    )
    save(ROOT / "station_results.json", res)


def white_station():
    """Load synced, stationary, idle-arm samples from the independent later session."""
    from replay_localization65 import positions

    with zipfile.ZipFile(ROOT / "white65.zip") as z:
        records = json.loads(z.read("records.json"))["records"]

        def take(index):
            pkt = records[index]
            frames = {name: z.read(m["file"]) for name, m in pkt["frames"].items()}
            pkt["state"]["positions"] = positions(pkt["state"])
            if np.ptp([m["stamp_s"] for m in pkt["frames"].values()]) > 0.15:
                raise ValueError("unsynced reference")
            return pkt, frames

        first, raw = take(5)
        ref = dict(session=first["session"], objects=initial_scene(first, raw))
        rows = []
        for k in (6, 7):
            packet, frames = take(k)
            for side in ("left", "right"):
                try:
                    _, info = solve_snapshot(
                        packet, frames, ref, side, records[0]["serial"]
                    )
                    rows.append(dict(frame=k, side=side, fit=info))
                except ValueError as e:
                    rows.append(dict(frame=k, side=side, hold=str(e)))
        save(
            ROOT / "white_station.json",
            dict(
                reference_frame=5,
                scene=ref,
                verification=rows,
                identity=records[0]["serial"],
                deployment=False,
            ),
        )


if __name__ == "__main__":
    with threadpool_limits(limits=1):
        run()
        white_station()
