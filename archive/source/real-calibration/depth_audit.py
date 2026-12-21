"""Single-plane depth consistency with a 23.4 mm grid size assumption."""

from grid_study import *
from localize65 import fit_plane
from tower_perception import depth_geometry


def run():
    samples = []
    depth_pose = Pose(CAL["depth"][0], Rotation.from_quat(CAL["depth"][1]).as_matrix())
    for r in collect():
        depth = decode_depth((T / (r["id"] + "_depth.bin")).read_bytes())
        G = r["grid"]
        center = G[:3, :3] @ grid.mean(0) + G[:3, 3]
        # Sample around nominal table height without using PnP's predicted z in the fit.
        roi = head.plane(r["head"], [0, 0, 1], [0, 0, 0.755]).mean(0)
        n, pt, count, mad = fit_plane(depth, CAL["depth_K"], depth_pose, roi, 0.085)
        delta = (center - pt) @ n * 1000
        axis = abs(np.dot(n, G[:3, 2]))
        angle = np.degrees(np.arccos(np.clip(axis, 0, 1)))
        measured_center = head.plane(r["head"], n, pt).reshape(6, 9, 3)
        lengths = np.hstack(
            [
                np.linalg.norm(np.diff(measured_center, axis=k), axis=2).ravel()
                for k in (0, 1)
            ]
        )
        cam = depth_geometry(depth)
        mask = depth > 0
        m = cam.origin + cam.rays[mask] * depth[mask, None]
        selected = m[np.linalg.norm(m[:, :2] - roi[:2] * 1000, axis=1) < 85]
        z_error = np.median(abs((selected - pt * 1000) @ n))
        samples.append(
            dict(
                source=r["id"],
                center_error_mm=delta,
                tilt_deg=angle,
                local_depth_points=count,
                inferred_pitch_mm=1000 * np.median(lengths),
                depth_mad_mm=mad * 1000,
                plane_residual_mm=z_error,
            )
        )
    summary = {
        k: np.percentile([s[k] for s in samples], [5, 50, 95])
        for k in ("center_error_mm", "tilt_deg", "inferred_pitch_mm", "depth_mad_mm")
    }
    save(
        ROOT / "depth_results.json",
        dict(
            quantiles_5_50_95=summary,
            rows=samples,
            scale_identified=False,
            absolute_ground_truth=None,
        ),
    )
    print(summary)


if __name__ == "__main__":
    with threadpool_limits(limits=1):
        run()
