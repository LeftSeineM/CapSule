"""Estimate pad clearance above a measured plane using two calibrated views.

Each view must localize the same physical point on the lower edge of a pad.
The routine never interprets arbitrary contour points as correspondences.
Distances are metres. The reported interval requires externally measured
camera and plane error bounds for the current volume and calibration.
"""

from dataclasses import dataclass
import numpy as np
from localize65 import Pose, rays_from_pixels, triangulate


@dataclass(frozen=True)
class TipView:
    pose: Pose
    intrinsics: np.ndarray
    distortion: np.ndarray
    fisheye: bool
    width: int
    height: int
    pixels: dict
    pixel_error: float


def checked_stationary(first, second, side):
    """Per-stage check, using synchronous official SDK joint and opening readback."""
    if side not in ("left", "right"):
        raise ValueError("unknown target arm")
    i = ("left", "right").index(side)
    q1, q2 = (np.asarray(x["q"], dtype=float).reshape(2, 6) for x in (first, second))
    g1, g2 = (np.asarray(x["grips"], dtype=float).reshape(2) for x in (first, second))
    if not np.isfinite([*q1[i], *q2[i], g1[i], g2[i]]).all():
        raise ValueError("invalid held arm readback")
    if np.max(abs(q1[i] - q2[i])) > 0.006 or abs(g1[i] - g2[i]) > 0.008:
        raise ValueError("target arm moved during camera repositioning")
    for key, leash in (
        ("lift_m", 0.002),
        ("head_pitch_rad", 0.003),
        ("head_yaw_rad", 0.003),
    ):
        d = abs(first[key] - second[key])
        if not np.isfinite(d) or d > leash:
            raise ValueError("head/depth reference moved")


def pixels(view):
    if set(view.pixels) != {"inner", "outer"}:
        raise ValueError("both matched pad landmarks are required")
    xy = np.array([view.pixels[k] for k in ("inner", "outer")], dtype=float)
    if xy.shape != (2, 2) or not np.isfinite(xy).all():
        raise ValueError("invalid pad pixels")
    if not np.isfinite(view.pixel_error) or not 0 < view.pixel_error <= 4:
        raise ValueError("invalid landmark readout uncertainty")
    if np.any(xy < 8) or np.any(xy > [view.width - 9, view.height - 9]):
        raise ValueError("pad landmark at image boundary")
    return xy


def cross_measure(
    head,
    wrist,
    surface_point,
    surface_normal,
    *,
    calibrated_bound_m=None,
    plane_bound_m=None,
    stamp_gap_s,
    verified_landmark_ids=False
):
    """Return signed distances and an error interval when independent bounds exist."""
    result = dict(status="observe", descent_authorized=False, closure_authorized=False)
    try:
        if verified_landmark_ids is not True:
            raise ValueError("same pad landmarks have not been verified")
        if not np.isfinite(stamp_gap_s) or not 0 <= stamp_gap_s <= 0.15:
            raise ValueError("unsynchronized views")
        a, b = pixels(head), pixels(wrist)
        p = np.asarray(surface_point, dtype=float).reshape(3)
        n = np.asarray(surface_normal, dtype=float).reshape(3)
        if (
            not np.isfinite([*p, *n]).all()
            or abs(np.linalg.norm(n) - 1) > 0.001
            or n[2] < 0.97
        ):
            raise ValueError("invalid table or board plane")
        directions = lambda view, uv: rays_from_pixels(
            uv, view.intrinsics, view.distortion, view.fisheye
        )
        xyz, valid, ang, miss = triangulate(
            head.pose,
            directions(head, a),
            wrist.pose,
            directions(wrist, b),
            min_angle_deg=12,
            max_miss=0.005,
        )
        if not valid.all():
            raise ValueError("poor parallax or mismatched pad landmarks")
        heights = (xyz - p) @ n
        result.update(
            status="estimated",
            distances_m=heights.tolist(),
            angles_deg=ang.tolist(),
            ray_miss_m=miss.tolist(),
            interval_m=None,
        )
        if calibrated_bound_m is None or plane_bound_m is None:
            return dict(result, reason="uncalibrated_absolute_bound")
        if (
            not np.isfinite([calibrated_bound_m, plane_bound_m]).all()
            or min(calibrated_bound_m, plane_bound_m) <= 0
        ):
            raise ValueError("invalid measured error budget")
        # Bound the first-order measurement response using all corners of the
        # pixel error boxes for the two views. Keep both pads separate.
        signs = np.array([(x, y) for x in (-1, 1) for y in (-1, 1)], dtype=float)
        heights_a = np.repeat(a, 16, axis=0)
        heights_b = np.repeat(b, 16, axis=0)
        ar = np.tile(np.repeat(signs, 4, axis=0), (2, 1)) * head.pixel_error
        br = np.tile(signs, (8, 1)) * wrist.pixel_error
        pts, valid, _, _ = triangulate(
            head.pose,
            directions(head, heights_a + ar),
            wrist.pose,
            directions(wrist, heights_b + br),
            min_angle_deg=12,
            max_miss=0.012,
        )
        if not valid.all():
            raise ValueError("pad-ray fit unstable under pixel noise")
        samples = ((pts - p) @ n).reshape(2, 16)
        extra = calibrated_bound_m + plane_bound_m
        interval = np.c_[samples.min(1) - extra, samples.max(1) + extra]
        return dict(result, status="measured_interval", interval_m=interval.tolist())
    except (ValueError, TypeError, IndexError, np.linalg.LinAlgError) as err:
        return dict(
            status="observe",
            reason=str(err),
            descent_authorized=False,
            closure_authorized=False,
        )
