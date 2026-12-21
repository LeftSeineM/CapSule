"""Reproduce the two equal-budget comparisons and the endpoint audit. No SDK access."""

from v002_eval import *
import yaml

from maintenance import identify_motion_error
from scipy.spatial.transform import Rotation
from collections import Counter


def stats(a):
    x = np.array(a)
    return (
        dict(
            n_frames=len(x),
            mean=float(x.mean()),
            median=float(np.median(x)),
            rmse=float(np.sqrt(np.mean(x * x))),
            p95=float(np.percentile(x, 95)),
            worst=float(x.max()),
        )
        if x.size
        else None
    )


def recheck():
    z = Series()
    idx = load(ROOT / "v002_instances.json")
    refp, reff = z.measurements("fixed")[0]
    old = zipfile.ZipFile(ROOT / "white65.zip")
    prior = json.loads(old.read("records.json"))["records"]
    reference = idx["reference_xyz_m"]
    records = []
    sums = {}
    first_correction = next(
        v["fit"]["rotation_rad"]
        for v in idx["rows"]
        if v["phase"] == "fixed" and "fit" in v
    )
    native = load(ROOT / "v002_intrinsics.json")
    assert native["robot_id"] == SN and z.read("owner.json")["serial"] == SN
    for s in ("left", "right"):
        model = native["topic list"][s + "_greep_camera"]
        assert model["lens_model"] == "fisheye_opencv" and (
            model["image_width"],
            model["image_height"],
        ) == (640, 480)
        assert np.allclose(
            model["camera_matrix"]["data"], lens(s)[0].ravel(), atol=1e-9, rtol=0
        )
        assert np.allclose(model["dist_coeffs"]["data"], lens(s)[1], atol=1e-9, rtol=0)
    modes = ["factory", "reuse", "quick", "local"]
    for phase in ["fixed", "right_view", "right_check", "before_home", "home"]:
        burst = z.measurements(phase)
        sums[phase] = {}
        per_phase = []
        for i, (packet, imgs) in enumerate(burst):
            q = packet["state"]["positions"]
            p = wrist(q, CAM)
            row = next(v for v in idx["rows"] if v["phase"] == phase and v["i"] == i)
            poses = {
                "factory": p,
                "reuse": p.updated(np.r_[np.zeros(3), idx["previous_correction"]]),
                "quick": p.updated(np.r_[np.zeros(3), first_correction]),
            }
            if "fit" in row:
                poses["local"] = p.updated(
                    np.r_[np.zeros(3), row["fit"]["rotation_rad"]]
                )
            metrics_by_model = {}
            for lab, pt in reference.items():
                obs = row[lab]["observed"]
                metrics_by_model[lab] = {}
                if obs is None:
                    continue
                rays = rays_from_pixels([obs], *lens(CAM), True)
                for mode, c in poses.items():
                    uv = native_pixels(c, np.array([pt]), CAM)[0]
                    cross = c.plane(rays, [0, 0, 1], pt)[0]
                    residual = (cross - pt) * 1000
                    metrics_by_model[lab][mode] = dict(
                        predicted_px=uv,
                        error_px=float(np.linalg.norm(uv - obs)),
                        planar_difference_mm=np.linalg.norm(residual),
                        xy_delta_mm=residual[:2],
                        signed_gap_mm=None,
                    )
            dep = decode_depth(imgs["depth"])
            lp = plane(dep)
            b = next(v for v in idx["scene"].values() if v["kind"] == "long")
            surface = board_surface(dep, b, b["dims"])
            item = dict(
                phase=phase,
                frame=i,
                raw_digests={s: t["sha256"] for s, t in packet["frames"].items()},
                skew_s=row["synchronized"],
                plane=lp,
                board=surface,
                v001_state=row["v001"],
                v002_selected=bool("fit" in row),
                evaluations=metrics_by_model,
            )
            records.append(item)
            per_phase.append(item)
        for mark in ("knot", "hole"):
            sums[phase][mark] = {}
            for mode in modes:
                vals = [
                    r["evaluations"][mark][mode]
                    for r in per_phase
                    if mode in r["evaluations"][mark]
                ]
                sums[phase][mark][mode] = {
                    k: stats([v[k] for v in vals])
                    for k in ["error_px", "planar_difference_mm"]
                }
        print(
            phase,
            "n",
            len(per_phase),
            "fits",
            sum(i["v002_selected"] for i in per_phase),
            "v1",
            Counter(i["v001_state"] for i in per_phase),
        )
        for k in ("knot", "hole"):
            print(
                k,
                [
                    (
                        tuple(
                            round(d[m]["median"], 2)
                            for m in ("error_px", "planar_difference_mm")
                        )
                        if d["error_px"]
                        else None
                    )
                    for d in sums[phase][k].values()
                ],
            )
    initial = refp["state"]
    final = z.measurements("home")[-1][0]["state"]
    request = z.read("right_view_plan.json")
    report = z.read("right_view/report.json")
    q0, q1 = np.array(request["request"]["command"]["path"])[:, 1]
    q = np.array(z.measurements("right_check")[-1][0]["state"]["q"][6:])
    delta = lambda b: 1000 * (fk(1, b)[0] - fk(1, q0)[0])

    def rotation(b):
        return (
            Rotation.from_matrix(fk(1, b)[1] @ fk(1, q1)[1].T).magnitude() * 180 / np.pi
        )

    motion = dict(
        robot_serial=SN,
        calibration_version="65-v001 nominal",
        status="uncertain",
        requested_delta_mm=delta(q1),
        encoder_estimated_delta_mm=delta(q),
        vision_measured_delta_mm=None,
        independent_reference_delta_mm=None,
        orientation_error_deg=rotation(q),
        payload_kg=None,
        measurement_uncertainty_mm=None,
        next_step="isolate trajectory; validate visibility model and following before further motion",
        sdk_elapsed_s=report["reply"]["elapsed_s"],
        planning_s=request["planning_s"],
        receipt=report["reply"]["outcome"],
        joint_residual_rad=report["reply"]["residual_rad"],
        **identify_motion_error(delta(q1), delta(q))
    )
    print(motion)
    print(
        "surface mm",
        np.round(
            np.percentile(
                [r["board"]["center"][2] * 1000 for r in records], [0, 50, 100]
            ),
            3,
        ),
    )
    print(
        "final",
        np.max(abs(np.array(final["q"]))),
        np.linalg.norm(delta(np.array(final["q"][6:]))),
    )
    print("skews", max(r["skew_s"] for r in records))
    save(
        ROOT / "v002_comparison.json",
        dict(
            summary=sums,
            rows=records,
            motion=motion,
            authorization=False,
            reset=dict(
                outcome=z.read("home/report.json")["reply"]["outcome"],
                sdk_s=z.read("home/report.json")["reply"]["elapsed_s"],
                state=final,
                max_joint_abs_rad=np.max(abs(np.array(final["q"]))),
                tcp_return_norm_mm=np.linalg.norm(delta(np.array(final["q"][6:]))),
            ),
            recording=z.read("sealed/report.json")["sealed"]["recording"],
            acquisition_clock="stationary post-command snapshots, joint timestamp unknown",
            sample_unit="one movement, one return, snapshots correlated",
            archival_scope="post-hoc image diagnostics only",
        ),
    )


if __name__ == "__main__":
    recheck()
