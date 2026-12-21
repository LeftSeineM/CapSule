"""Offline upper-post decision audit. Only pre-release inputs enter the checks."""
from dataclasses import dataclass
import csv
import json
from pathlib import Path

import cv2
import numpy as np

from replay_grasp import ROOT, SCALE, SEARCH_SPAN, top_view, wrist_pose
from parallel_grasp import measure_edges
from robot import CAL, DIMS
from sdk_observation import align
from vision import cloud, rectangle


@dataclass(frozen=True)
class Surface:
    center: np.ndarray
    along: np.ndarray
    size: np.ndarray


def read_bgr(path):
    return cv2.imdecode(np.frombuffer(path.read_bytes(), np.uint8), cv2.IMREAD_COLOR)


def board_surface(raw_depth, expected_top, dims):
    """Find one connected, dimensionally consistent top surface in metric space."""
    meta = dict(depth=CAL["depth"], intr=dict(di=[CAL["depth_K"]],
                                              ci=[CAL["head_K"], CAL["head_D"]]))
    _, depth = align(np.zeros((720, 1280, 3), np.uint8), raw_depth, meta)
    points = cloud(depth)
    valid = (depth > 0) & (np.abs(points[:, :, 2] - expected_top) < .009)
    mask = cv2.morphologyEx(valid.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8))
    _, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    surfaces = []
    for index in np.flatnonzero(stats[:, -1] > 500):
        if not index:
            continue
        xy = points[valid & (labels == index), :2] * 1000
        if len(xy) < 500:
            continue
        center, along, size = rectangle(xy)
        if np.all(np.abs(size - np.asarray(dims[:2]) * 1000) < 15):
            surfaces.append(Surface(center, along, np.asarray(size)))
    if len(surfaces) != 1:
        raise ValueError("支撑面不唯一或不可见")
    return surfaces[0]


def held_offset(image, joints, side, dims):
    """Estimate the block center from its far end, excluding the near vertical face."""
    tcp = wrist_pose(joints, side)[0]
    offsets = []
    for dz in (.006, .011, .016):
        view = top_view(image, joints, side, tcp[2] + dz)
        rows, cols = np.array(view.shape[:2]) // 2
        half_strip = round(dims[1] * 1000 / SCALE / 6)
        rgb = view[:, cols-half_strip:cols+half_strip].astype(float)
        signal = np.median(rgb[:, :, 2] - rgb[:, :, 0], axis=1)
        for threshold in (15, 19, 23):
            boundary = np.flatnonzero(signal[:rows] < threshold)
            if signal[rows] < threshold or len(boundary) == 0:
                raise ValueError("柱端不可辨")
            extent = (rows - boundary[-1] - 1) * SCALE
            if not .2 < extent / (dims[0] * 1000) < .85:
                raise ValueError("柱端长度异常")
            offsets.append(extent - dims[0] * 500)
    return np.array(offsets)


def board_edge_in_wrist(image, joints, side, top, dims):
    """Estimate the exposed far rim on both sides, outside the held post."""
    view = top_view(image, joints, side, top)
    chroma = view[:, :, 2].astype(float) - view[:, :, 0]
    rows, cols = np.array(chroma.shape) // 2
    sides = []
    for sign in (-1, 1):
        edges = []
        # Sample outside jaw occlusion. Reject edges cut off by the field of view.
        for position in dims[1] * 1000 + np.arange(0, 13, 2):
            u = cols + sign * round(position / SCALE)
            if u < 4 or u + 4 >= chroma.shape[1]:
                raise ValueError("超出腕图视野")
            signal = np.median(chroma[:, u-4:u+5], axis=1)
            wood = np.convolve((signal > 15).astype(float), np.ones(11), "valid")
            hits = np.flatnonzero(wood >= 10)
            if len(hits) and hits[0] > 5:
                edges.append((rows - hits[0]) * SCALE)
        if len(edges) < 4 or np.ptp(np.percentile(edges, [25, 75])) > 10:
            raise ValueError("板边遮挡或分歧过大")
        sides.append(np.median(edges))
    return float(np.mean(sides))


def gripped_patch_shift(lift, carry):
    """Reject reuse of an in-hand estimate if the wood texture has moved."""
    def texture(frame):
        gray = cv2.cvtColor(frame, cv2.COLOR_BGR2GRAY).astype(np.float32)
        return cv2.GaussianBlur(gray, (3, 3), .7) - cv2.GaussianBlur(gray, (0, 0), 4)

    src, dst = texture(lift), texture(carry)
    h, w = src.shape
    y, x = h // 2, w // 2
    patch = src[y-36:y+36, x-28:x+28]
    window = dst[y-56:y+56, x-48:x+48]
    if patch.std() < 1:
        return None
    response = cv2.matchTemplate(window, patch, cv2.TM_CCOEFF_NORMED)
    _, value, _, pos = cv2.minMaxLoc(response)
    return float(np.linalg.norm(np.subtract(pos, 20))) if value > .75 else None


def estimate_seat(surface, axis, center, dims):
    """Compare center displacement and heading with a rectangular support."""
    normal = np.array([surface.along[1], -surface.along[0]])
    if normal[0] < 0:
        normal = -normal
    yaw = np.degrees(np.arccos(np.clip(abs(normal @ axis), 0, 1)))
    lateral = np.array([-axis[1], axis[0]])
    half_span = 500 * (dims[0] * abs(normal @ axis) + dims[1] * abs(normal @ lateral))
    displacement = (center - surface.center) @ normal
    end_margin = surface.size[0] / 2 - abs((center - surface.center) @ surface.along)
    end_margin -= 500 * (dims[0] * abs(surface.along @ axis) + dims[1] * abs(surface.along @ lateral))
    return float(displacement), float(yaw), float(surface.size[1]/2 - half_span), float(end_margin)


def check_grasp(before_close, side, dims):
    angles = []
    if before_close is not None:
        image, joints, plane = before_close
        for adjust in (-.003, 0, .003):
            edges = measure_edges(top_view(image, joints, side, plane + adjust), SCALE, SEARCH_SPAN)
            if edges is not None and abs(edges.width_mm - dims[1]*1000) < 8:
                angles.append(edges.yaw_deg)
    if len(angles) >= 2 and np.ptp(angles) <= 5 and abs(np.median(angles)) > 8:
        grasp = "先校正夹角"
    elif len(angles) != 3 or np.ptp(angles) > 5:
        grasp = "缺抓前证据"
    else:
        grasp = "夹角初筛通过"
    return grasp, round(float(np.median(angles)), 1) if angles else ""


def screen_seat(surface, offsets, lift_image, carry, side, top, dims):
    tcp, _, _, _, down = wrist_pose(carry[1], side)
    axis = -down
    block = tcp[:2] * 1000 + axis * np.median(offsets)
    error, angle, centered_margin, end_margin = estimate_seat(surface, axis, block, dims)
    shift = gripped_patch_shift(lift_image, carry[0])
    wrist_error = None
    try:
        rim = board_edge_in_wrist(*carry, side, top, dims)
        wrist_error = float(np.median(offsets) - rim + DIMS["long"][1] * 500)
    except ValueError:
        pass
    # A screening result can flag an issue, never authorize opening the gripper.
    if angle > 12:
        result = "先校正朝向"
    elif shift is None or shift > 5:
        result = "复查在手姿态"
    elif end_margin <= 0:
        result = "检查板端"
    elif wrist_error is None:
        result = "补观测板边"
    elif abs(wrist_error) > surface.size[1]/4:
        result = "远侧偏心，重新对齐" if wrist_error > 0 else "近侧偏心，重新对齐"
    elif abs(error - wrist_error) > surface.size[1]/4:
        result = "头腕分歧，补观测"
    else:
        result = "进入近场复核"
    conflict = wrist_error is None or abs(error - wrist_error) > surface.size[1]/4
    measurements = (min(offsets), max(offsets), surface.size[1], error, angle,
                    centered_margin, end_margin, wrist_error, shift)
    values = ["" if v is None else round(float(v), 1) for v in measurements]
    return [*values, "需复测" if conflict else "一致", result]


def review(depth, lift, carry, side, top, dims, before_close=None):
    grasp = check_grasp(before_close, side, dims)
    surface = board_surface(depth, top, DIMS["long"])
    offsets = held_offset(*lift, side, dims)
    seat = screen_seat(surface, offsets, lift[0], carry, side, top, dims)
    return [*grasp, *seat]


def from_archive(trial):
    root = ROOT / ("65_搭塔准备同步续跑_mainright" + trial)
    def record(stage):
        return json.loads(Path(f"{root}{stage}_回执.json").read_bytes())["joints"]
    def wrist(stage):
        return read_bgr(Path(f"{root}{stage}_right.jpg")), record(stage)
    raw = Path(f"{root}lift_depth.bin").read_bytes()
    depth = cv2.imdecode(np.frombuffer(raw[raw.index(b"\x89PNG"):], np.uint8), -1)
    floor = .756
    top = floor + DIMS["post"][2] + DIMS["long"][2]
    return depth, wrist("lift"), wrist("carry"), "right", top, DIMS["post"], (
        *wrist("touch"), floor + DIMS["post"][2])


def historical_control():
    archive = ROOT.parents[1] / ".tmp/sdk-tower"
    folder = archive / "tower-sdk-65-03_left_middle_upper_left01"
    records = json.loads((folder / "result.json").read_bytes())["records"]
    def joints(stage):
        q = [r["q"][0] for name, _, r in records if name == stage][-1]
        return {f"left_arm_joint{i}": a for i, a in enumerate(q, 1)}
    depth = np.frombuffer((archive / "first_board_done/0.raw").read_bytes(), np.uint16)
    lift = read_bgr(folder / "test_lift_wrist.jpg"), joints("test_lift")
    carry = read_bgr(folder / "at_drop_wrist.jpg"), joints("carry")
    return depth.reshape(400, 640), lift, carry, "left", .811, DIMS["post"]


if __name__ == "__main__":
    cases = [(name, from_archive(name)) for name in ("up", "redo", "mid")]
    cases.append(("历史左上柱", historical_control()))
    with (ROOT / "65_上柱放置前复核.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["案例", "闭爪前", "夹角估计度", "夹中纵偏下界mm", "夹中纵偏上界mm",
                         "支撑观测宽mm", "预测中心横偏mm", "朝向差度", "居中后最小侧余量mm",
                         "端部余量mm", "腕部相对横偏估计mm", "夹中纹理位移像素", "头腕校验", "放置前"])
        for name, args in cases:
            try:
                row = [name, *review(*args)]
            except ValueError as exc:
                row = [name, *([""] * 12), "补充观测 " + str(exc)]
            print(row)
            writer.writerow(row)
