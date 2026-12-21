"""Offline perception for a parallel jaw grasp. No robot or task dependencies."""

from dataclasses import dataclass
from itertools import combinations

import cv2
import numpy as np


@dataclass(frozen=True)
class ParallelEdges:
    """Offsets in the rectified plane, with origin at the projected tool center."""

    across_mm: float
    yaw_deg: float
    width_mm: float
    shared_mm: float
    midpoint_mm: tuple[float, float]
    normal: tuple[float, float]


def measure_edges(image_bgr, mm_per_pixel, jaw_span_mm):
    """Find two opposed edges across the tool, without prior object width.

    The caller supplies a metric top view centered on the tool. Image +x
    follows the jaw axis. The midpoint is local to the visible section.
    """
    if not np.isfinite([mm_per_pixel, jaw_span_mm]).all() or min(mm_per_pixel, jaw_span_mm) <= 0:
        raise ValueError("Expected positive image scale and jaw span")
    center = (np.array(image_bgr.shape[:2][::-1]) - 1) / 2
    light = cv2.cvtColor(image_bgr, cv2.COLOR_BGR2GRAY)
    # Separate changes in material from cast shadows using colour differences.
    colour = image_bgr.astype(np.float32)
    chroma = np.clip(128 + 3 * (colour[:, :, 2] - colour[:, :, 0]), 0, 255).astype(np.uint8)
    detector = cv2.createLineSegmentDetector(cv2.LSD_REFINE_STD)
    edges = []
    for channel in (chroma, light):
        lines = detector.detect(cv2.GaussianBlur(channel, (5, 5), 1))[0]
        if lines is None:
            continue
        for pair in lines.reshape(-1, 2, 2):
            segment = (pair - center) * mm_per_pixel
            dx, dy = segment[1] - segment[0]
            if abs(dx) > abs(dy) or abs(dy) < jaw_span_mm * 0.2:
                continue
            edges.append((segment, np.arctan(dx / dy)))

    candidates = []
    for (first, a), (second, b) in combinations(edges, 2):
        if abs(a - b) > np.deg2rad(6):
            continue
        angle = (a + b) / 2
        normal = np.array([np.cos(angle), -np.sin(angle)])
        along = np.array([-normal[1], normal[0]])
        low, high = sorted([first.mean(axis=0) @ normal, second.mean(axis=0) @ normal])
        width = high - low
        if not low < 0 < high or width > jaw_span_mm:
            continue
        start = max(min(first @ along), min(second @ along))
        end = min(max(first @ along), max(second @ along))
        if end - start < max(width * 0.5, jaw_span_mm * 0.2):
            continue
        if max(start, -end) > jaw_span_mm * 0.25:
            continue
        across = (low + high) / 2
        # Prefer continuous opposing boundaries near the intended grasp.
        score = end - start - abs(across) - abs(a - b) * jaw_span_mm
        midpoint = across * normal + (start + end) / 2 * along
        result = ParallelEdges(float(across), float(np.degrees(-angle)), float(width),
                               float(end - start), tuple(midpoint), tuple(normal))
        candidates.append((score, result))
    if not candidates:
        return None
    candidates.sort(key=lambda candidate: -candidate[0])
    best_score, best = candidates[0]
    for score, other in candidates[1:]:
        if score < best_score * 0.9:
            break
        if (abs(other.across_mm - best.across_mm) > jaw_span_mm * 0.08
                or abs(other.width_mm - best.width_mm) > jaw_span_mm * 0.12
                or abs(other.yaw_deg - best.yaw_deg) > 8):
            return None
    return best
