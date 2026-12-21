"""Read only saved wrist images and joint receipts. No SDK or simulator."""

import csv
import json
from pathlib import Path
from time import perf_counter

import cv2
import numpy as np

from parallel_grasp import measure_edges
from robot import CAL, DIMS, TCP, fk


ROOT = Path(__file__).resolve().parent
SCALE = 0.5  # mm per pixel in a local orthographic view
SEARCH_SPAN = 90.0  # mm, search bounds only, not a commanded gripper width
CASES = [
    # Archive group, observation id, object profile, active wrist(s), work surface z [m].
    ("全程续跑", "touchone", "post", ["left"], .7533),
    ("全程续跑", "touchtwo", "post", ["right"], .7533),
    ("搭塔续排", "leftresettouch", "post", ["left"], .755),
    ("搭塔续排", "rightresettouch", "post", ["right"], .755),
    ("搭塔重跑", "frontlefttouch", "post", ["left"], .756),
    ("搭塔重跑", "frontrighttouch", "post", ["right"], .756),
    ("搭塔准备同步续跑", "upperrighttouch", "post", ["right"], .756),
    ("搭塔准备同步续跑", "mainrightuptouch", "post", ["right"], .756),
    ("搭塔准备同步续跑", "mainrightredotouch", "post", ["right"], .756),
    ("搭塔准备同步续跑", "mainrightmidtouch", "post", ["right"], .756),
    ("全程续跑", "touchboard", "long", ["left", "right"], .755),
    ("全程续跑", "retryboard", "long", ["left", "right"], .755),
    ("长板内移", "inboardtouch", "long", ["left", "right"], .755),
    ("长板新腕姿", "wristtouch", "long", ["left", "right"], .755),
    ("搭塔准备", "preptouch", "long", ["left", "right"], .756),
    ("搭塔准备", "prepfinetouch", "long", ["left", "right"], .756),
]


def wrist_pose(joints, side):
    index = ("left", "right").index(side)
    camera = CAL["wrist"][index]
    q = [joints[f"{side}_arm_joint{j}"] for j in range(1, 7)]
    tcp, rotation = fk(index, q)
    mount = np.array(camera["T"]).reshape(4, 4)
    origin = tcp + rotation @ (mount[:3, 3] - TCP)
    orientation = rotation @ mount[:3, :3]
    x_axis = -rotation[:2, 1]
    x_axis = x_axis / np.linalg.norm(x_axis)
    y_axis = np.array([-x_axis[1], x_axis[0]])
    if y_axis @ orientation[:2, 1] < 0:
        y_axis = -y_axis
    return tcp, origin, orientation, x_axis, y_axis


def top_view(image, joints, side, top_m):
    camera = CAL["wrist"][("left", "right").index(side)]
    tcp, origin, orientation, x_axis, y_axis = wrist_pose(joints, side)
    # Interpolate the smooth projection map, keeping the output metric grid unchanged.
    y, x = np.indices((41, 31), dtype=np.float64)
    xy = (8*x[..., None] - 120) * x_axis + (8*y[..., None] - 160) * y_axis
    world = np.empty((*x.shape, 3))
    world[:, :, :2] = tcp[:2] + xy * (SCALE / 1000)
    world[:, :, 2] = top_m
    local = (world - origin) @ orientation
    uv, _ = cv2.fisheye.projectPoints(
        local.reshape(-1, 1, 3), np.zeros(3), np.zeros(3),
        np.array(camera["K"]).reshape(3, 3), np.asarray(camera["D"]))
    grid = uv.reshape(*x.shape, 2).astype(np.float32)
    if np.any(local[:, :, 2] <= 0):
        raise ValueError("观测面在相机视野外")
    y_out, x_out = np.indices((321, 241), dtype=np.float32)
    grid = cv2.remap(grid, x_out/8, y_out/8, cv2.INTER_LINEAR)
    return cv2.remap(image, grid, None, cv2.INTER_LINEAR, borderMode=cv2.BORDER_REPLICATE)


def replay():
    for group, stage, profile, sides, floor in CASES:
        prefix = f"65_{group}_{stage}"
        receipt = json.loads((ROOT / f"{prefix}_回执.json").read_bytes())
        for side in sides:
            filename = f"{prefix}_{side}.jpg"
            image = cv2.imdecode(np.frombuffer((ROOT / filename).read_bytes(), np.uint8), 1)
            start = perf_counter()
            view = top_view(image, receipt["joints"], side, floor + DIMS[profile][2])
            result = measure_edges(view, SCALE, SEARCH_SPAN)
            elapsed = (perf_counter() - start) * 1000
            nominal = DIMS[profile][1] * 1000
            values = ["", "", "", ""]
            if result:
                values = [round(v, 2) for v in (result.width_mm, result.width_mm - nominal,
                                                result.across_mm, result.yaw_deg)]
            yield [filename, profile, side, nominal, *values, round(elapsed, 2)]


if __name__ == "__main__":
    rows = list(replay())
    with (ROOT / "65_平行夹持边离线复核.csv").open("w", encoding="utf-8-sig", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["图像", "物件", "腕", "名义宽mm", "估计宽mm", "有符号宽差mm",
                         "横向偏差mm", "平面角差度", "处理毫秒"])
        writer.writerows(rows)
    for row in rows:
        print(row[0], row[4:])
