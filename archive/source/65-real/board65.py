"""EX001 / 65. Read-only experimental localization for a stationary long board.
All transforms are estimates; never hand a map shift to an IK or motion command.
A reference expires on any scene change, contact, regrasp, target or frame change.
"""

from pathlib import Path
import hashlib
import numpy as np
import cv2
from robot import CAL, DIMS
from tower_support import board_surface, decode_depth
from tower_perception import Wrist
from tower_cycle import inventory
from align_vision import image_measure
from align_multiview import extra_edges
from localize65 import Pose, unit
from wrist65 import assess, check
import robot

SERIAL = "CONFIGURE_DEVICE_SERIAL"
CAL_SHA = hashlib.sha256(
    Path(robot.__file__).with_name("calibration.json").read_bytes()
).hexdigest()
VALIDATED_CAL = "23bd9cf5076edc5deb762b43712e2d469df29c829c48e60f810eb7af27c42cdd"
SIDES = ("left", "right")


def normal(obj):
    d = unit(obj["axis"])
    check(d.shape == (2,), "bad_axis")
    return np.array([d[1], -d[0]])


def head_reference(head_jpg, depth_bytes):
    """Supply an unobscured pre-approach pair at the calibrated head position."""
    depth = decode_depth(depth_bytes)
    _, objects = inventory(head_jpg, depth)
    matches = [o for o in objects if o["kind"] == "long"]
    check(len(matches) == 1, "nonunique_board")
    board = matches[0]
    surf = board_surface(depth, board, DIMS["long"])
    validate_surface(surf)
    return dict(board=board, depth=surf, visible_objects=objects)


def validate_surface(surf):
    check(surf.get("status") == "surface", "incomplete_depth")
    check(
        np.isfinite(surf["center"]).all()
        and len(surf["center"]) == 3
        and 0.70 < surf["center"][2] < 0.95,
        "bad_depth_center",
    )
    check(
        52 <= surf["width_mm"] <= 75
        and surf["strips"] >= 5
        and 322 < surf["span_mm"] < 415,
        "unsupported_depth_outline",
    )
    check(abs(np.diff(surf["end_top_m"])[0]) < 0.006, "tilted_board")
    normal(surf)


def local_features(raw, joints, side, ref):
    check(side in SIDES, "side")
    b = ref["board"]
    validate_surface(ref["depth"])
    check(b["kind"] == "long" and np.allclose(b["dims"], DIMS["long"]), "target")
    top = b["support_z"] + b["dims"][2]
    check(abs(top - ref["depth"]["center"][2]) < 0.005, "height_conflict")
    im = cv2.imdecode(np.frombuffer(raw, np.uint8), 1)
    w = Wrist((im, joints), side)
    out = dict(
        eye=w.eye,
        rot=w.rot,
        tcp=w.tcp,
        fit=assess(im, joints, side, ref["depth"]["center"][2]),
    )
    for key, r in [
        ("main", image_measure(raw, joints, side, top, "long")),
        ("grad", extra_edges(raw, joints, side, top, b["dims"])),
    ]:
        if r.get("action") == "measured":
            out[key] = dict(
                center=r["target"]["center"],
                axis=r["target"]["axis"],
                width=r["width_mm"],
            )
    return out


def check_section(a, ref):
    """Color fill and edge gradients must recover the same section. Correlated tests."""
    check("main" in a and "grad" in a, "edge_pair_missing")
    v, w = a["main"], a["grad"]
    n = normal(ref["depth"])
    vals = np.array([v["center"][:2], w["center"][:2]], float)
    check(
        np.isfinite(vals).all() and np.linalg.norm(vals[0] - vals[1]) < 0.003,
        "edge_center_conflict",
    )
    check(
        all(abs(unit(x["axis"]) @ n) > 0.975 for x in (v, w)), "edge_heading_conflict"
    )
    check(
        all(55 < x["width"] < 81 for x in (v, w)) and abs(v["width"] - w["width"]) < 5,
        "edge_width_conflict",
    )
    check(
        abs(
            (vals.mean(0) - ref["depth"]["center"][:2])
            @ np.asarray(ref["depth"]["axis"])
        )
        < 0.183,
        "outside_board",
    )
    return vals.mean(0)


def bind(a, ref):
    xy = check_section(a, ref)
    n = normal(ref["depth"])
    offset = (xy - ref["depth"]["center"][:2]) @ n
    check(abs(offset) < 0.050, "registration_outside_range")
    pose = Pose(a["eye"], a["rot"])
    return dict(origin=pose.origin, R=pose.R, bias_m=offset, normal=n)


def registered(a, ref, anchor):
    """Only an across-board translation, never recover an invisible end from this."""
    cam = Pose(a["eye"], a["rot"])
    start = Pose(anchor["origin"], anchor["R"])
    delta = cam.origin - start.origin
    angle = np.degrees(
        np.arccos(np.clip((np.trace(cam.R.T @ start.R) - 1) * 0.5, -1, 1))
    )
    check(
        angle < 12 and np.linalg.norm(delta[:2]) < 0.07 and abs(delta[2]) < 0.105,
        "pose_change",
    )
    xy = check_section(a, ref)
    n = normal(ref["depth"])
    check(
        np.allclose(anchor["normal"], n) and abs(anchor["bias_m"]) < 0.05,
        "reference_changed",
    )
    corrected = xy - anchor["bias_m"] * n
    change_mm = float((corrected - ref["depth"]["center"][:2]) @ n * 1000)
    return dict(
        raw_xy_m=xy,
        section_xy_m=corrected,
        static_discrepancy_mm=change_mm,
        map_conflict=bool(abs(change_mm) > 5),
        change_deg=angle,
        travel_mm=1000 * np.linalg.norm(delta),
        along_known=False,
        absolute_accuracy_known=False,
    )


def validate_packet(meta):
    check(
        meta.get("serial") == SERIAL
        and meta.get("calibration_sha256") == CAL_SHA == VALIDATED_CAL,
        "camera_identity",
    )
    check(
        all(
            isinstance(meta.get(k), str) and meta[k].strip()
            for k in ("scene", "target", "frame")
        ),
        "missing_identifier",
    )
    check(meta.get("static_before_contact") is True, "state_unknown")
    check(
        0 <= meta["skew_s"] <= 0.15
        and 0 <= meta["age_s"] <= 0.5
        and np.isfinite(meta["time_s"]),
        "stale_or_unsynced",
    )


def check_hashes(meta, images):
    for side, raw in images.items():
        check(
            isinstance(raw, bytes)
            and raw
            and hashlib.sha256(raw).hexdigest() == meta["sha256"][side],
            "image_provenance",
        )


def validate_joints(joints):
    check(
        abs(joints["head_pitch_joint"] - 0.179474) < 0.004
        and abs(joints["head_yaw_joint"]) < 0.004
        and abs(joints["lift_joint"] - 0.5) < 0.005,
        "reference_pose",
    )
    for s in SIDES:
        check(0.65 < joints[s + "_arm_gripper"] < 0.9, "open_grips_required")
        q = np.array([joints[f"{s}_arm_joint{i}"] for i in range(1, 7)])
        check(
            np.isfinite(q).all()
            and (q >= np.array(CAL["limits"])[0]).all()
            and (q <= np.array(CAL["limits"])[1]).all(),
            "joint_range",
        )


class BoardSession:
    """One static pre-contact scene. The caller supplies capture provenance, never a live handle."""

    def __init__(self, meta, joints, head, depth):
        validate_packet(meta)
        validate_joints(joints)
        check_hashes(meta, dict(head=head, depth=depth))
        self.ref = head_reference(head, depth)
        self.key = (meta["scene"], meta["target"])
        self.last = meta["time_s"]
        self.seen = {meta["frame"]}
        self.anchors = {}
        self.closed = False

    def end(self):
        self.closed = True
        self.anchors.clear()

    def observe(self, meta, joints, images):
        result = dict(status="observe", motion_authorized=False, arms={})
        try:
            check(not self.closed, "session_ended")
            validate_packet(meta)
            validate_joints(joints)
            check(
                (meta["scene"], meta["target"]) == self.key
                and 0 < meta["time_s"] - self.last <= 120
                and meta["frame"] not in self.seen,
                "scene_or_time_changed",
            )
            check(
                set(images) == set(SIDES)
                and all(isinstance(x, bytes) and x for x in images.values())
                and images["left"] != images["right"],
                "need_both_wrists",
            )
            check_hashes(meta, images)
            self.last = meta["time_s"]
            self.seen.add(meta["frame"])
            for s in SIDES:
                a = local_features(images[s], joints, s, self.ref)
                d = result["arms"][s] = dict(image=a["fit"])
                try:
                    if s not in self.anchors:
                        self.anchors[s] = bind(a, self.ref)
                        d["map_status"] = "anchor_only"
                    else:
                        d["map"] = registered(a, self.ref, self.anchors[s])
                        d["map_status"] = (
                            "observe_map"
                            if d["map"]["map_conflict"]
                            else "relative_section"
                        )
                except ValueError as e:
                    d["map_status"] = str(e)
                    if str(e) == "pose_change":
                        self.anchors.pop(s, None)
            if all(
                r["image"]["status"] == "image_only" for r in result["arms"].values()
            ):
                result["status"] = "paired_pixels_only"
            else:
                result["reason"] = "incomplete_jaw_evidence"
        except (
            ValueError,
            KeyError,
            TypeError,
            IndexError,
            AttributeError,
            cv2.error,
        ) as exc:
            self.closed = True
            self.anchors.clear()
            result["arms"] = {}
            result["reason"] = str(exc)
        return result
