"""Offline EX001 observations, mm internally. No actuator or live SDK dependencies."""

from dataclasses import dataclass
from functools import lru_cache

import cv2
import numpy as np
from scipy.spatial.transform import Rotation

from post_review import (
    Surface,
    CAL,
    DIMS,
    estimate_seat,
    gripped_patch_shift,
    wrist_pose,
    SCALE,
    measure_edges,
    SEARCH_SPAN,
    rectangle,
)


@dataclass(frozen=True)
class DepthMap:
    origin: np.ndarray
    rays: np.ndarray


@lru_cache(maxsize=4)
def depth_map(intrinsics, position, quaternion, shape):
    k = np.array(intrinsics).reshape(3, 3)
    v, u = np.indices(shape, dtype=np.float32)
    rays = np.stack(
        [(u - k[0, 2]) / k[0, 0], (v - k[1, 2]) / k[1, 1], np.ones_like(u)], axis=-1
    )
    rotation = Rotation.from_quat(quaternion).as_matrix()
    return DepthMap(np.array(position) * 1000, (rays @ rotation.T).astype(np.float32))


def depth_geometry(depth):
    if depth.dtype != np.uint16 or depth.shape != (400, 640):
        raise ValueError("深度格式不符")
    o, q = CAL["depth"]
    return depth_map(tuple(CAL["depth_K"]), tuple(o), tuple(q), depth.shape)


def surface_from_depth(depth, predicted_top, dims):
    """Use native rays without RGB warping or hole filling. Reject ambiguous tops."""
    g = depth_geometry(depth)
    height = g.origin[2] + g.rays[:, :, 2] * depth
    valid = (depth > 0) & (np.abs(height - predicted_top * 1000) <= 9)
    mask = cv2.morphologyEx(
        valid.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((5, 5), np.uint8)
    )
    _, labels, stats, _ = cv2.connectedComponentsWithStats(mask)
    candidates = []
    for idx in np.flatnonzero(stats[1:, -1] >= 500) + 1:
        selected = (labels == idx) & valid
        if selected.sum() < 500:
            continue
        xy = g.origin[:2] + g.rays[selected, :2] * depth[selected, None]
        center, along, size = rectangle(xy)
        if np.all(np.abs(size - np.asarray(dims[:2]) * 1000) < 15):
            candidates.append(
                (
                    Surface(center, along, np.array(size)),
                    float(np.median(height[selected])),
                )
            )
    if len(candidates) != 1:
        raise ValueError("板面缺失或不唯一")
    return candidates[0]


@lru_cache(maxsize=2)
def metric_grid(wide=False):
    half_x, half_y = (240, 200) if wide else (120, 160)
    y, x = np.indices((half_y//4+1, half_x//4+1))
    v, u = np.indices((2*half_y+1, 2*half_x+1), dtype=np.float32)
    return (x * 8 - half_x) * SCALE / 1000, (y * 8 - half_y) * SCALE / 1000, u / 8, v / 8


class Wrist:
    def __init__(self, sample, side):
        self.image, joints = sample
        if self.image.shape != (480, 640, 3):
            raise ValueError("腕图尺寸不符")
        self.tcp, self.eye, self.rot, self.right, self.down = wrist_pose(joints, side)
        model = CAL["wrist"][int(side == "right")]
        self.k = np.array(model["K"]).reshape(3, 3)
        self.dist = np.array(model["D"])

    def project(self, xy, z):
        local = np.empty((*xy.shape[:-1], 3))
        local[..., :2] = xy - self.eye[:2]
        local[..., 2] = z - self.eye[2]
        local = local @ self.rot
        if local[..., 2].min() <= 0:
            raise ValueError("观测面越出相机前方")
        uv, _ = cv2.fisheye.projectPoints(
            local.reshape(-1, 1, 3), np.zeros(3), np.zeros(3), self.k, self.dist
        )
        return uv.reshape(xy.shape)

    def view(self, z, wide=False):
        x, y, u, v = metric_grid(wide)
        xy = self.tcp[:2] + x[..., None] * self.right + y[..., None] * self.down
        uv = self.project(xy, z).astype(np.float32)
        dense = cv2.remap(uv, u, v, cv2.INTER_LINEAR)
        return cv2.remap(
            self.image, dense, None, cv2.INTER_LINEAR,
            borderMode=cv2.BORDER_CONSTANT if wide else cv2.BORDER_REPLICATE
        )


def wood(image):
    return image[:, :, 2].astype(np.float32) - image[:, :, 0]


def inspect_grasp(sample, side, dims):
    image, joints, plane = sample
    camera = Wrist((image, joints), side)
    angles = []
    for dz in (0, -0.003, 0.003):
        view = camera.view(plane + dz)
        edge = measure_edges(view, SCALE, SEARCH_SPAN)
        if edge and abs(edge.width_mm - dims[1] * 1000) < 8:
            angles.append(edge.yaw_deg)
    if len(angles) < 2 or np.ptp(angles) > 5:
        return {"action": "补观测夹边"}
    # Fit the visible end faces along the measured axis, independent of wood grain.
    view = camera.view(plane)
    angle = float(np.median(angles))
    rot = cv2.getRotationMatrix2D((120, 160), angle, 1)
    plane_view = cv2.warpAffine(view, rot, (241, 321))
    signal = wood(plane_view)
    lo, hi = np.percentile(signal, [15, 95])
    if hi - lo < 10:
        return {"action": "木块边界不清"}
    binary = (signal > (lo + hi) / 2).astype(np.uint8)
    _, labels, stats, centers = cv2.connectedComponentsWithStats(binary)
    idx = labels[160, 120]
    if idx == 0 or stats[idx, -1] < 500:
        return {"action": "未找到夹持目标"}
    yy, xx = np.where(labels == idx)
    u0, u1 = np.percentile(xx, [4, 96])
    v0, v1 = np.percentile(yy, [4, 96])
    span = np.array([u1 - u0, v1 - v0]) * SCALE
    if np.any(np.abs(span - np.array(dims[1::-1]) * 1000) > 16):
        return {"action": "复核木块尺寸", "angle": angle}
    corners = np.array([[u0, v0], [u1, v0], [u1, v1], [u0, v1]])
    xy = (
        np.c_[corners, np.ones(4)] @ cv2.invertAffineTransform(rot).T - [120, 160]
    ) * SCALE
    world = camera.tcp[:2] + (xy[:, :1] * camera.right + xy[:, 1:] * camera.down) / 1000
    polygon = camera.project(world, plane)
    offset = xy.mean(axis=0)
    action = (
        "旋转对齐"
        if abs(angle) > 8
        else "更新抓取中心" if np.linalg.norm(offset) > 5 else "夹角与中心初筛通过"
    )
    return dict(
        angle=angle,
        polygon=polygon.tolist(),
        center=polygon.mean(0).tolist(),
        offset=offset.tolist(),
        action=action,
        valid_planes=len(angles),
    )


def detect_opening_parts(depth, floor):
    """Identify visible slabs and post tops by dimensions, using one current frame."""
    g = depth_geometry(depth)
    points = g.origin + g.rays * depth[..., None]
    found = {}
    for kind in ("post", "short", "long"):
        dims = DIMS[kind]
        expected = floor * 1000 + dims[2] * 1000
        mask = (np.abs(points[:, :, 2] - expected) < 7) & (depth > 0)
        closed = cv2.morphologyEx(
            mask.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((4, 4), np.uint8)
        )
        _, labels, stats, _ = cv2.connectedComponentsWithStats(closed)
        objects = []
        for idx in np.flatnonzero(stats[1:, -1] > 90) + 1:
            pts = points[mask & (labels == idx)]
            if len(pts) < 60:
                continue
            center, axis, spans = rectangle(pts[:, :2])
            ratios = spans / (np.array(dims[:2]) * 1000)
            if np.all(ratios < 1.15) and np.all(
                ratios > (0.55 if kind == "post" else 0.8)
            ):
                if axis[1] < 0:
                    axis = -axis
                objects.append(
                    dict(
                        center=[*(center / 1000), floor + dims[2]],
                        axis=axis.tolist(),
                        dims=dims,
                        support_z=floor,
                        visible_mm=spans,
                    )
                )
        found[kind] = objects
    return found


def in_hand(eye, dims):
    """Measure the visible far edge. Intersect the center strip for each height."""
    offsets = []
    for dz in (0.006, 0.011, 0.016):
        view = eye.view(eye.tcp[2] + dz)
        half = round(dims[1] * 1000 / SCALE / 6)
        signal = np.median(wood(view[:, 120 - half : 120 + half]), axis=1)
        for threshold in (15, 19, 23):
            edges = np.flatnonzero(signal[:160] < threshold)
            if signal[160] < threshold or not len(edges):
                continue
            length = (159 - edges[-1]) * SCALE
            if 0.2 < length / (dims[0] * 1000) < 0.85:
                offsets.append(length - dims[0] * 500)
    if len(offsets) < 6:
        raise ValueError("夹中物体轮廓不完整")
    return np.array(offsets)


def rim_in_view(eye, height, dims):
    signal = wood(eye.view(height / 1000))
    edges = []
    for sign in (-1, 1):
        samples = []
        for position in dims[1] * 1000 + np.arange(0, 13, 2):
            u = 120 + sign * round(position / SCALE)
            if not 4 <= u < signal.shape[1] - 4:
                continue
            values = np.median(signal[:, u - 4 : u + 5], axis=1)
            hits = np.flatnonzero(
                np.convolve((values > 15).astype(float), np.ones(11), "valid") >= 10
            )
            if len(hits) and hits[0] > 5:
                samples.append([sign * position, (hits[0] - 160) * SCALE])
        if (
            len(samples) < 4
            or np.ptp(np.percentile(np.array(samples)[:, 1], [25, 75])) > 10
        ):
            return None, []
        edges.append(np.median(samples, axis=0))
    uv = [
        eye.project(
            eye.tcp[:2] + (x * eye.right + y * eye.down) / 1000, height / 1000
        ).tolist()
        for x, y in edges
    ]
    return -float(np.mean(edges, axis=0)[1]), uv


def facing_depth(depth, eye, board, height, dims):
    """Near vertical face in a narrow strip. Valid only for a roughly square approach."""
    g = depth_geometry(depth)
    z = g.origin[2] + g.rays[:, :, 2] * depth
    tcp = eye.tcp * 1000
    # Exclude mixed board/post depth near the bottom and gripper above the face.
    valid = (z > height + 0.36 * dims[2] * 1000) & (z < height + 0.86 * dims[2] * 1000)
    points = g.origin[:2] + g.rays[valid, :2] * depth[valid, None]
    normal = np.array([board.along[1], -board.along[0]])
    if normal @ (-eye.down) < 0:
        normal = -normal
    across = (points - tcp[:2]) @ board.along
    near = (points - tcp[:2]) @ normal
    region = (np.abs(across) < dims[1] * 300) & (near < 0) & (near > -dims[0] * 1500)
    if region.sum() < 20 or np.ptp(across[region]) < 10:
        return None
    face = (points[region] - board.center) @ normal
    if np.ptp(np.percentile(face, [10, 90])) > 16:
        return None
    # Reobserve the exposed part of the support in this same depth snapshot.
    surface = np.abs(z - height) < 7
    plane = g.origin[:2] + g.rays[surface, :2] * depth[surface, None]
    delta = plane - board.center
    along = delta @ board.along
    lateral = delta @ normal
    keep = (
        (np.abs(along) < board.size[0] * 0.43)
        & (np.abs((plane - tcp[:2]) @ board.along) > dims[1] * 1800)
        & (np.abs(lateral) < board.size[1] * 0.65)
    )
    if keep.sum() < 300:
        return None
    lo, hi = np.percentile(lateral[keep], [1, 99])
    if abs(hi - lo - board.size[1]) > 12 or abs(lo + hi) > 14:
        return None
    return float(np.median(face) + dims[0] * 500 - (lo + hi) / 2)


def compare(geometry, offsets, lift, carry, side, dims, near_depth):
    board, height = geometry
    eye = Wrist(carry, side)
    shift = gripped_patch_shift(lift[0], carry[0])
    center = eye.tcp[:2] * 1000 - eye.down * np.median(offsets)
    projected, angle, margin, end = estimate_seat(board, -eye.down, center, dims)
    rim, pixels = rim_in_view(eye, height, dims)
    wrist = (
        None if rim is None else float(np.median(offsets) - rim + DIMS["long"][1] * 500)
    )
    direct = None
    if near_depth is not None and angle <= 12:
        direct = facing_depth(near_depth, eye, board, height, dims)
    conflict = direct is not None and wrist is not None and abs(direct - wrist) > 10
    if angle > 12:
        result = "调整柱子朝向"
    elif shift is None or shift > 5 or end <= 0 or wrist is None or conflict:
        result = "补充观测"
    elif abs(wrist) > board.size[1] / 4:
        result = "向机器人方向修正" if wrist > 0 else "向远离机器人方向修正"
    elif direct is None:
        result = "腕图初筛通过，缺同步深度"
    elif abs(direct) > board.size[1] / 4:
        result = "补充观测"
    else:
        result = "进入支撑与撤手复核"
    return dict(
        arm_projection=projected,
        wrist=wrist,
        direct=direct,
        board_center=board.center.tolist(),
        board_size=board.size.tolist(),
        board_axis=board.along.tolist(),
        top=height,
        yaw=angle,
        grip_shift=shift,
        in_hand=float(np.median(offsets)),
        end=end,
        centered_margin=margin,
        rim=pixels,
        action=result,
    )
