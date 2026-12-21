"""Cross-checks only. Compare the new plane with past touch observations and report scene change."""

from table65 import *
from pathlib import Path
from datasets import ROOT, load, save
from v014_validate import frames, object_stats


def run():
    static = read(ROOT / "v014_table.npz")
    m = read(ROOT / "v014_markerless.npz")
    q = load(ROOT / "v012_planes.json")
    current = load(ROOT / "v014_validation.json")["stages"]["D"]["plank"]
    before = object_stats(frames("restore"), static)
    pts = np.array([v["lowest"] for v in q["points"]])
    present = design(pts) @ m["plane"]
    previous = design(pts) @ q["depth_plane"]
    e = present - previous
    move = (
        np.array(current["xy_mm"]) - np.array(before["xy_mm"])
        if before["valid"]
        else None
    )
    out = dict(
        archived_points=14,
        scope="Plane agreement across sessions. No independent motion accuracy or force calibration.",
        center_shift_from_v012_mm=m["plane"][2] - q["depth_plane"][2],
        different_environment=True,
        plane_difference_at_contacts_mm=e,
        inside_prior_hull=[v["in_hull"] for v in q["points"]],
        prior_touches_against_new_plane_mm=pts[:, 2] - present,
        refit_for_arm=False,
        initial_board=before,
        plank_xy_change_mm=move,
        markerless_board=current,
        grasp_enabled=False,
    )
    save(ROOT / "v014_crosscheck.json", out)
    print(
        "plane difference vs 14 prior projections", np.percentile(abs(e), [50, 95, 100])
    )
    print("plank change", move, "first estimate", before.get("dims_mm"))


if __name__ == "__main__":
    run()
