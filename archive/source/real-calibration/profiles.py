"""Conservative, versioned research snapshots. No live session."""

from datasets import *
from grid_study import collect, pose_groups
from motion import SN65, SN85
from maintenance import quick_calibration_check


def write_once(name, record):
    path = ROOT / name
    if path.exists():
        existing = load(path)
        if existing != json.loads(
            json.dumps(
                record, ensure_ascii=False, default=lambda x: np.asarray(x).tolist()
            )
        ):
            raise ValueError("profile already exists, allocate a new version")
    else:
        save(path, record)


def summarize():
    grid = load(ROOT / "grid_results.json")
    rows = collect()
    grp = {
        s: {v["id"]: v["group"] for v in pose_groups(rows, s)}
        for s in ("left", "right")
    }
    chosen = {}
    for r in grid["three_views"]:
        group = tuple(grp[s][r["id"]] for s in grp)
        chosen.setdefault(group, r)
    scene = load(ROOT / "bundle_results.json")
    qa = load(ROOT / "white_check.json")
    motion = load(ROOT / "motion_records.json")
    bench = {}
    for s in ("left", "right"):
        events = [r for r in grid[s]["camera_motion"] if r["is_motion"]]
        groups = {}
        for x in events:
            groups.setdefault(x["start"].rsplit("_", 1)[0], []).append(
                x["difference_mm"]
            )
        bench[s] = dict(
            pairs=len(events),
            groups=groups,
            per_sequence_median=metrics([np.median(x) for x in groups.values()]),
            pairs_descriptive={
                k: v
                for k, v in metrics([x["difference_mm"] for x in events]).items()
                if "bootstrap" not in k
            },
        )
    paired = {
        m: metrics([r[m]["head_px"] for r in chosen.values()])
        for m in ("prior", "camera")
    }
    anchors = [x["plane"]["center_mm"] for x in qa["summary"]]
    accepted = [i for i, x in enumerate(qa["summary"]) if x["use_for_multiple_cameras"]]
    r = dict(
        current_scene="white",
        checked_frames=accepted,
        white_table_reference_mm=[min(anchors), max(anchors)],
        cross_camera=dict(
            paired_pose_count=len(chosen),
            pairs=[dict(groups=g, id=r["id"]) for g, r in chosen.items()],
            heldout_head_px=paired,
        ),
        camera_motion_distance=bench,
    )
    save(ROOT / "summary.json", r)
    for serial, ds, filename in [
        (SN65, T, "cal65-v001.json"),
        (SN85, S85, "cal85-v001.json"),
    ]:
        camera_file = ds / "calibration.json"
        sp = dict(
            robot_serial=serial,
            version="v001",
            state="nominal_reference",
            validated=False,
            source=str(camera_file.relative_to(W)),
            calibration_digest=digest(camera_file),
            configuration="EX001 nominal as archived",
            model=load(camera_file),
            load_state="unknown",
            payload_kg=None,
            effort_unit=None,
            verified_force_calibration=False,
            auto_application=False,
            archive_rows=sum(m["robot_serial"] == serial for m in motion),
            stable_successor=None,
            required_check="fresh serial and configuration, independent noncontact reference and holdout",
        )
        if serial == SN65:
            sp.update(
                current_surface="white",
                observed_lift_m=qa["last"]["lift_m"],
                sdk=qa["device_health"]["sdk_version"],
                head_raw_wh=[1280, 720],
                depth_raw_wh=[640, 400],
                wrist_raw_wh=[640, 480],
                assumed_depth_scale_m=0.001,
                verified_absolute_height_mm=None,
                health="arm motor RPC timeout on read-only sampling",
                equipment_mode="research_only",
            )
        else:
            sp.update(
                current_surface=None,
                archive_surface="wood",
                urdf_sha256=digest(S85 / "live85.urdf"),
                identity="historical project records only",
                hardware_currently_verified=False,
            )
        write_once(filename, sp)
        print(filename, sp["archive_rows"])
    print(paired)


if __name__ == "__main__":
    summarize()
