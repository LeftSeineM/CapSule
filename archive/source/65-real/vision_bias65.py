"""EX001 #65 long board. Compensate a static cross-camera registration error.
Only the *map comparison* uses the bias. No Cartesian target is moved by it.
The sole extra result usable by TowerCycle is an unloaded in-plane remeasurement
candidate. No closure/height/clearance/permission is inferred from registration.
"""

from copy import deepcopy
from hashlib import sha256
from time import time
import cv2
import numpy as np
from align_multiview import angle_deg, check_stations
from align_vision import grasp_review
from robot import DIMS
from tower_perception import Wrist
from wrist65 import assess, check
from board65 import (
    SIDES,
    SERIAL,
    CAL_SHA,
    VALIDATED_CAL,
    bind,
    registered,
    normal,
    validate_surface,
    validate_joints,
)


def validate_frame(context, packet, frames, *, archive=False):
    """Check source, channel hashes and stamps. Archive mode has no live clock."""
    check(
        context["serial"] == SERIAL and CAL_SHA == VALIDATED_CAL,
        "identity_or_calibration",
    )
    check(context["source"] == ("archive" if archive else "sdk"), "wrong_source")
    check(
        packet["session"]
        and packet["session"] == context["session"]
        and not packet["errors"],
        "wrong_session",
    )
    legacy = archive and packet["recording"].get("archive_verified") is True
    check(legacy or packet["recording"].get("healthy") is True, "no_recording")
    st = packet["state"]
    j = st["positions"]
    validate_joints(j)
    for key, field in (
        ("lift_m", "lift_joint"),
        ("head_pitch_rad", "head_pitch_joint"),
        ("head_yaw_rad", "head_yaw_joint"),
    ):
        check(abs(st[key] - j[field]) < 1e-4, "head_or_lift_mismatch")
    check(
        np.allclose(
            st["q"],
            [j[f"{s}_arm_joint{k}"] for s in SIDES for k in range(1, 7)],
            atol=1e-5,
            rtol=0,
        ),
        "joint_mismatch",
    )
    check(
        np.allclose(
            st["grips"], [j[s + "_arm_gripper"] for s in SIDES], atol=1e-5, rtol=0
        ),
        "grip_mismatch",
    )
    stamps = []
    hashes = []
    for name in ("head", "depth", *SIDES):
        m = packet["frames"][name]
        check(
            m["view"] == name
            and m["source"] == ("station_archive" if legacy else "sdk"),
            "bad_camera",
        )
        check(m["sha256"] == sha256(frames[name]).hexdigest(), "wrong_image")
        stamps.append(m["stamp_s"])
        hashes.append(m["sha256"])
    check(
        len(set(hashes)) == 4 and np.isfinite(stamps).all() and np.ptp(stamps) <= 0.15,
        "unsynced",
    )
    if not archive:
        check(-0.10 <= time() - max(stamps) and time() - min(stamps) <= 0.50, "expired")
    return np.asarray(stamps, float), tuple(hashes)


def paired_features(fusion, selected, frames, joints, top):
    surf = fusion["head"]["surface"]
    validate_surface(surf)
    check(abs(surf["center"][2] - top) < 0.005, "surface_height_change")
    check(not fusion["head"].get("reason"), "invalid_head")
    check(fusion.get("reason") in (None, "wrist_conflict"), "other_veto")
    agreement = check_stations(fusion["measurements"], surf, DIMS["long"])
    # Do not register a wrong station, a rotation error or a clipped board end.
    check(agreement.get("reason") in (None, "wrist_conflict"), "bad_station")
    check(max(agreement["yaw_difference_deg"]) <= 7, "yaw_conflict")
    gaps = agreement["observed_end_errors_mm"]
    check(gaps and max(gaps) <= DIMS["long"][1] * 250, "end_conflict")
    check(
        np.isfinite(
            [
                *gaps,
                *agreement["lateral_mm"],
                *agreement["yaw_difference_deg"],
                *agreement["end_gap_mm"],
            ]
        ).all(),
        "nonfinite_station",
    )
    out = {}
    for side in SIDES:
        m = selected[side]
        check(
            m["action"] == "measured" and m["contact"]["status"] == "no_veto",
            "contact_or_edge",
        )
        im = cv2.imdecode(np.frombuffer(frames[side], np.uint8), 1)
        w = Wrist((im, joints), side)
        near = assess(im, joints, side, surf["center"][2])
        check(
            near["status"] == "image_only" and min(near["gaps_px"]) > 0,
            "jaw_unverified",
        )
        cue = m["pixel_cue"]
        check(
            cue is not None
            and cue["gap_px"] > 0
            and abs(cue["center_px"] - near["center_px"]) <= 7,
            "image_disagreement",
        )
        extra = fusion["registration_edges"][side]
        check(extra.get("action") == "measured", "missing_second_edge")
        a = dict(eye=w.eye, rot=w.rot, fit=near, tcp=w.tcp)
        for k, v in [("main", m), ("grad", extra)]:
            a[k] = dict(
                center=v["target"]["center"],
                axis=v["target"]["axis"],
                width=v["width_mm"],
            )
        out[side] = a
    return surf, agreement, out


def validate_delta(old, new, delta):
    # Image offset has parallax from the fingers' own height. Only compare
    # DIFFERENCES at a similar posture, not millimetres from the absolute offset.
    def relative(arm):
        cue = arm["fit"]
        return float(66 * cue["center_px"] / np.ptp(cue["edges_px"]))

    d = (np.array(new["tcp"]) - old["tcp"]) * 1000
    n = np.asarray(old["fit"]["across"])
    expected = -float(d[:2] @ n)
    along = float(d[:2] @ [n[1], -n[0]])
    change = relative(new) - relative(old)
    check(
        3 < abs(expected) < 25
        and abs(d[2]) <= 4
        and abs(along) <= 3
        and np.linalg.norm(new["rot"] - old["rot"]) < 0.06,
        "no_planar_baseline",
    )
    check(expected * change > 0 and abs(expected - change) < 2, "motion_disagreement")
    check(
        abs(delta) > 1
        and delta * relative(new) > 0
        and abs(delta) <= abs(relative(new)),
        "direction_or_scale_conflict",
    )
    return dict(
        fk_mm=expected, observed_mm=change, disagreement_mm=abs(expected - change)
    )


def compare(measured, surface, bias_mm):
    """Project a separate copy into the head map. Never return mapped IK inputs."""
    n = normal(surface)
    shadow = deepcopy(measured)
    for side in SIDES:
        delta = np.r_[n * bias_mm[side] * 0.001, 0.0]
        for k in ("source", "target"):
            shadow[side][k]["center"] = (
                np.asarray(measured[side][k]["center"]) - delta
            ).tolist()
    return check_stations(shadow, surface, DIMS["long"])


# Registration only. These are differences between depth estimates of the
# stationary board, never clearance limits or permitted descent distances.
NORMAL_Z_MM = 3.0
RECHECK_Z_MM = 5.0


def height_evidence(ref, current, ref_strip=None, current_strip=None):
    """Allow a noisy aggregate only when both ends and the middle stay put.

    These regions share a depth sensor. Agreement is evidence of repeatability,
    not an independent calibration of the distance to a finger.
    """
    dz = abs(current["center"][2] - ref["center"][2]) * 1000
    check(np.isfinite(dz) and dz <= RECHECK_Z_MM + 1e-9, "scene_moved")
    evidence = dict(delta_mm=float(dz), mode="normal", limit_mm=NORMAL_Z_MM)
    if dz <= NORMAL_Z_MM + 1e-9:
        return evidence
    check(ref_strip is not None and current_strip is not None, "height_strip_missing")
    samples = np.asarray(
        [
            [*ref["end_top_m"], ref_strip],
            [*current["end_top_m"], current_strip],
        ],
        dtype=float,
    )
    check(
        samples.shape == (2, 3) and np.isfinite(samples).all(), "height_regions_missing"
    )
    centers = np.asarray([ref["center"][2], current["center"][2]])
    check(np.max(abs(samples - centers[:, None])) <= 0.006, "height_regions_disagree")
    changes = np.abs(samples[1] - samples[0]) * 1000
    check(np.max(changes) <= NORMAL_Z_MM + 1e-9, "height_regions_moved")
    return dict(
        evidence,
        mode="three_region_recheck",
        limit_mm=RECHECK_Z_MM,
        region_delta_mm=changes.tolist(),
    )


def compatible(ref, current, ref_strip=None, current_strip=None):
    delta = np.subtract(current["center"], ref["center"]) * 1000
    n = normal(ref)
    check(
        abs(delta[:2] @ n) <= 5 and abs(delta[:2] @ ref["axis"]) <= 8,
        "scene_moved",
    )
    check(
        abs(angle_deg(ref["axis"], current["axis"])) <= 2
        and np.dot(ref["axis"], current["axis"]) > 0.99,
        "board_rotated",
    )
    check(
        abs(ref["width_mm"] - current["width_mm"]) <= 5
        and abs(ref["span_mm"] - current["span_mm"]) <= 12,
        "outline_changed",
    )
    return height_evidence(ref, current, ref_strip, current_strip)


class WristRegistration:
    """Per SDK session, board and scene. Never persist calibration to the next run."""

    def __init__(self):
        self.reset()

    def reset(self):
        self.anchor = None
        self.last = None
        self.key = None

    def review(
        self, context, binding, packet, frames, selected, fusion, top, *, archive=False
    ):
        result = dict(
            status="observe", motion_authorized=False, absolute_height_mm=None
        )
        try:
            check(
                binding["part"] == "base_board"
                and binding["phase"] in ("approach", "align"),
                "wrong_phase",
            )
            check(
                binding["scene_id"] == context["scene_id"]
                and binding["session"] == context["session"],
                "wrong_binding",
            )
            key = (
                binding["session"],
                binding["scene_id"],
                binding["scene_version"],
                binding["part"],
                archive,
            )
            if key != self.key:
                self.reset()
                self.key = key
            stamps, digests = validate_frame(context, packet, frames, archive=archive)
            if self.last is not None:
                check(
                    (stamps > self.last[0]).all()
                    and all(x != y for x, y in zip(digests[-2:], self.last[1][-2:])),
                    "repeated_frame",
                )
            self.last = (stamps, digests)
            surface, raw, arms = paired_features(
                fusion, selected, frames, packet["state"]["positions"], top
            )
            current = {
                "depth": deepcopy(surface),
                "strip": fusion["head"].get("plane_m"),
            }
            now = float(np.max(stamps))
            result.update(
                raw_mm=raw["lateral_mm"],
                center_px={s: arms[s]["fit"]["center_px"] for s in SIDES},
            )
            if not self.anchor or now - self.anchor["stamp"] > 120:
                models = {s: bind(arms[s], current) for s in SIDES}
                self.anchor = dict(
                    stamp=now,
                    models=models,
                    arms=arms,
                    ref=current,
                    hashes=digests,
                    grips=packet["state"]["grips"][:],
                )
                return dict(result, status="anchor_only", reason="require_new_frame")
            a = self.anchor
            result["height_check"] = compatible(
                a["ref"]["depth"], surface, a["ref"]["strip"], current["strip"]
            )
            check(
                np.max(abs(np.subtract(a["grips"], packet["state"]["grips"]))) < 0.015,
                "grip_changed",
            )
            check(
                all(x != y for x, y in zip(digests[-2:], a["hashes"][-2:])),
                "reused_anchor",
            )
            for s in SIDES:
                m = registered(arms[s], a["ref"], a["models"][s])
                check(not m["map_conflict"], "map_moved")
            bias = {s: float(a["models"][s]["bias_m"] * 1000) for s in SIDES}
            mapped = compare(fusion["measurements"], surface, bias)
            result.update(
                anchor_stamp=a["stamp"],
                bias_mm=bias,
                corrected_mm=mapped["lateral_mm"],
                end_errors_mm=mapped["observed_end_errors_mm"],
            )
            check(
                "reason" not in mapped and max(map(abs, mapped["lateral_mm"])) <= 5,
                "residual_conflict",
            )
            result["status"] = "registered"
            if raw.get("reason") != "wrist_conflict":
                return result
            # Only propose a local XY correction when the jaw and metric wrist agree.
            # Aligned, replan, no contact, and height evidence always remain separate.
            local = grasp_review(
                fusion["measurements"], DIMS["long"], station_confirmed=True
            )
            if local["action"] != "align":
                return dict(result, reason="reobserve_before_close")
            result["delta_check"] = {}
            for s in SIDES:
                hand = local["arms"][s]
                if hand["action"] != "align":
                    continue
                delta = np.asarray(hand["delta_mm"][:2]) @ np.asarray(
                    selected[s]["source"]["axis"]
                )
                # The calibrated fallback is translation-dominant, never a yaw repair.
                if abs(hand["yaw_deg"]) > 5:
                    return dict(result, reason="needs_rotation")
                try:
                    result["delta_check"][s] = validate_delta(
                        a["arms"][s], arms[s], delta
                    )
                except ValueError as err:
                    return dict(result, reason=str(err))
            if not archive:
                check(time() - min(stamps) <= 0.50, "expired")
            return dict(result, status="lateral_candidate", review=local)
        except (
            ValueError,
            IndexError,
            KeyError,
            TypeError,
            AttributeError,
            ZeroDivisionError,
            cv2.error,
            np.linalg.LinAlgError,
        ) as err:
            self.anchor = None
            result.update(status="observe", reason=str(err))
            return result
