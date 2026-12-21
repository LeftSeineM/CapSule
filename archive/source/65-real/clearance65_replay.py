"""From workspace root, run with -B. Reads archived data only, JSON on stdout."""

import sys
import json
import hashlib
from pathlib import Path
from dataclasses import replace
import numpy as np
from clearance65_shadow import audit, Box, Stamp, Evidence, FRAME, SERIAL

T = Path(__file__).resolve().parent
ROOT = T.parents[1]
S = ROOT / ".tmp/height65_dec19"
sys.path[:0] = [str(ROOT / ".tmp/cap_cv"), str(T.parent / "PROVE机器人自主标定")]
from datasets import load, rgb, rays_from_pixels, cv2
from tower_perception import Wrist
from tower_clearance import arm_models, screen
from robot import fk

# Historical corner annotations from v020. They never enter the library.
UV = np.array([[282, 110], [361, 108], [367, 232], [272, 232], [355, 259], [288, 258]], float)
TEMPLATE = np.array(
    [[31, 19, 19], [31, -19, 19], [-31, -19, 19], [-31, 19, 19], [-31, -19, -19], [-31, 19, -19]],
    float,
)
CAL = hashlib.sha256((T / "calibration.json").read_bytes()).hexdigest()


def stamp(source, t):
    return Stamp(SERIAL, CAL, FRAME, t, source, None)


def capture(version, stage):
    folder = S / (version + "_live") / stage
    row = load(folder / "records.json")["records"][-1]
    owner = load(S / (version + "_owner.json"))
    if owner["serial"] != SERIAL or owner["session"] != row["session"]:
        raise ValueError("archive identity mismatch")
    for m in row["frames"].values():
        if hashlib.sha256((folder / m["file"]).read_bytes()).hexdigest() != m["sha256"]:
            raise ValueError("capture digest mismatch")
    return row


def wrist_box(row):
    frame = row["frames"]["left"]
    raw = (S / "v020_live/initial" / frame["file"]).read_bytes()
    cam = Wrist((rgb(raw), row["state"]["positions"]), "left")
    rays = np.ascontiguousarray(rays_from_pixels(UV, cam.k, cam.dist, True)[:, :2])
    ok, rv, tv = cv2.solvePnP(TEMPLATE, rays, np.eye(3), None, flags=cv2.SOLVEPNP_ITERATIVE)
    if not ok:
        raise ValueError("corner fit failed")
    rot = cv2.Rodrigues(rv)[0]
    xyz = TEMPLATE @ rot.T + tv[:, 0]
    pred = cv2.fisheye.projectPoints(xyz[None], np.zeros(3), np.zeros(3), cam.k, cam.dist)[
        0
    ].reshape(-1, 2)
    if xyz[:, 2].min() <= 0 or np.linalg.norm(pred - UV, axis=1).max() >= 6:
        raise ValueError("invalid historical fit")
    return Box(
        "first_post",
        cam.eye + cam.rot @ tv[:, 0] * 0.001,
        cam.rot @ rot,
        [0.062, 0.038, 0.038],
        stamp("wrist_fit", frame["stamp_s"]),
    )


def load_case(arms, dims):
    """Held-out vertical move. Upright, rigid grasp is a replay hypothesis only.
    Use a yaw-independent bounding square around a visible bottom patch.
    The coordinates are patch estimates, not surveyed corners.
    """
    p = S / "v021_live"
    first = load(p / "preseat_proof.json")
    second = load(p / "touchready_proof.json")
    before, after = capture("v021", "begin"), capture("v021", "preseat")
    for record, proof in [(before, first), (after, second)]:
        if (
            min(v["stamp_s"] for v in record["frames"].values())
            != proof["request"]["evidence_stamp"]
            or record["state"] != proof["request"]["expected"]
        ):
            raise ValueError("unpaired observation")
    q = np.array(first["request"]["command"]["path"])
    widths = np.tile(before["state"]["grips"], (len(q), 1))
    aq = np.array(after["state"]["q"]).reshape(1, 2, 6)
    ag = np.array([after["state"]["grips"]])
    t = first["request"]["evidence_stamp"]
    measurements = first["measured"]
    bottom = np.median([v["bottom_mm"] for v in measurements])
    xy = np.median([v["center_mm"] for v in measurements], axis=0)
    floor = (bottom - first["gap_mm"]) / 1000
    world = np.r_[xy / 1000, bottom / 1000 + dims[2] / 2]
    flange = arms[0].fk(q[0, 0])[0]
    R = flange[:3, :3].T
    span = 2 * np.hypot(*dims[:2])
    payload = Box(
        "first_post",
        R @ (world - flange[:3, 3]),
        R,
        [span, span, dims[2]],
        replace(stamp("patch_envelope", t), frame=arms[0].flange),
    )
    ev = Evidence(
        SERIAL,
        CAL,
        t,
        1.0,
        stamp("joint", t),
        stamp("table", t),
        False,
        "left",
        q[0],
        widths[0],
        payload,
    )
    report = audit(arms, q, widths, floor, [], ev)
    t2 = second["request"]["evidence_stamp"]
    final = audit(
        arms,
        aq,
        ag,
        floor,
        [],
        replace(ev, now_s=t2, state=stamp("joint", t2), start_q=aq[0], start_grips=ag[0]),
    )
    z = (fk(0, aq[0, 0])[0][2] - fk(0, q[0, 0])[0][2]) * 1000
    return dict(
        authorized_motion=False,
        assumption="upright rigid payload, yaw-independent XY envelope",
        plan_samples=len(report["samples"]),
        start_gap_estimate_mm=first["gap_mm"],
        requested_dz_mm=-first["travel_mm"],
        fk_readback_dz_mm=z,
        estimated_gap_change_mm=second["gap_mm"] - first["gap_mm"],
        gap_change_minus_fk_dz_mm=second["gap_mm"] - first["gap_mm"] - z,
        plan_end=report["samples"][-1]["table"][0],
        readback_end=final["samples"][0]["table"][0],
        final_gap_estimate_mm=second["gap_mm"],
        findings=report["findings"],
        end_findings=final["findings"],
    )


def run():
    origin = capture("v019", "initial")
    initial = capture("v020", "initial")
    obj = load(S / "v019_live/route.json")["object"]
    head = Box.upright("first_post", obj, stamp("head_prior", origin["frames"]["head"]["stamp_s"]))
    wrist = wrist_box(initial)
    arms = arm_models()
    results = {}
    # Isolate the archived first post only. No claim about the rest of the scene.
    floor = obj["support_z"] + 0.004
    scene = dict(floor=floor, objects={"first_post": obj})
    for version, stage in [
        ("v019", "center2"),
        ("v020", "rise"),
        ("v020", "forward"),
        ("v020", "forward2"),
        ("v020", "forward3"),
        ("v020", "carry"),
    ]:
        base = S / (version + "_live")
        proof = load(base / (stage + "_proof.json"))
        req = proof["request"]
        state = req["expected"]
        q = np.array(req["command"]["path"])
        grips = np.tile(state["grips"], (len(q), 1))
        after = capture(version, stage)
        held = stage == "carry"
        sources = [] if held else [head]
        if stage == "rise":
            sources.append(wrist)
            if initial["state"] != state:
                raise ValueError("wrong wrist snapshot")
        now = (
            max(f["stamp_s"] for f in initial["frames"].values())
            if stage == "rise"
            else req["evidence_stamp"]
        )
        e = Evidence(
            SERIAL,
            CAL,
            now,
            1.0,
            stamp("start", req["evidence_stamp"]),
            head.stamp,
            False,
            "left" if held else "empty",
            np.reshape(state["q"], (2, 6)),
            state["grips"],
        )
        plan = audit(arms, q, grips, floor, sources, e)
        aq = np.reshape(after["state"]["q"], (1, 2, 6))
        ag = np.array([after["state"]["grips"]])
        t = after["frames"]["head"]["stamp_s"]
        actual = audit(
            arms,
            aq,
            ag,
            floor,
            sources,
            replace(e, now_s=t, state=stamp("end", t), start_q=aq[0], start_grips=ag[0]),
        )
        if not plan["samples"] or not actual["samples"]:
            raise ValueError([plan["findings"], actual["findings"]])
        old = None if held else screen(arms, q, grips, scene, set(), fast=False)["conflicts"]
        old_end = None if held else screen(arms, aq, ag, scene, set(), fast=False)["conflicts"]
        name = version + "_" + stage
        results[name] = dict(
            legacy_plan_first_post_only=old,
            legacy_end_first_post_only=old_end,
            plan_samples=len(plan["samples"]),
            plan_profiles=[p for p in plan["profiles"] if p["side"] == "left"],
            readback_profiles=[p for p in actual["profiles"] if p["side"] == "left"],
            findings=plan["findings"],
            end_findings=actual["findings"],
            authorized_motion=False,
        )
        if stage == "center2":
            dense = []
            for n in (2, 30, 101):
                trial = screen(
                    arms, np.linspace(*q, n), np.linspace(*grips, n), scene, set(), fast=True
                )
                dense.append(dict(samples=trial["samples"], conflicts=trial["conflicts"]))
            if [d["conflicts"] for d in dense] != [[], ["first_post"], ["first_post"]]:
                raise ValueError("legacy sampling case changed")
            row = plan["samples"][results[name]["plan_profiles"][0]["minimum_sample"]]
            results[name].update(
                legacy_resampling=dense, minimum=row["objects"][0], minimum_fraction=row["waypoint"]
            )
        if stage == "rise":
            profiles = results[name]["plan_profiles"]
            distances = [[p[k] for p in profiles] for k in ("start_mm", "end_mm")]
            reference = [proof["report"][k] for k in ("distance_start_mm", "distance_end_mm")]
            if not np.allclose(distances, reference, atol=0.01, rtol=0):
                raise ValueError("v020 distance regression")
            results[name].update(
                start=plan["samples"][0],
                observations=plan["observations"],
                comparisons=plan["comparisons"],
            )
    results["v021_preseat"] = load_case(arms, obj["dims"])
    return results


if __name__ == "__main__":
    print(json.dumps(run(), ensure_ascii=False, allow_nan=False, indent=2))
