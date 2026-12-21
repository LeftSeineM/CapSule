"""Offline retiming of archived single-arm transit only. No SDK session or dispatch."""

import csv
import json
from math import sqrt
import numpy as np
from scipy.interpolate import BPoly

from robot import fk, LIMIT
from sdk65_motion import check_shape, Fault, ARMS
from tower_replay import LEGACY, ROOT, load

PERIOD = 0.035
CASES = {
    "cont": {"jretreat": "右底柱撤回"},
    "board3": {
        "mwithdraw": "长板撤回",
        "vleftwithdraw": "左上柱撤回",
        "zdrightcarry": "右上柱搬运",
    },
    "bs2": {
        "tgwithdraw": "短板撤回",
        "tlcapcarry": "顶块搬运",
        "tocapwithdraw": "顶块撤回",
        "tproofapproach": "屋顶接近",
        "uiroofcarry": "屋顶搬运",
        "ulfinalexit": "屋顶撤回",
    },
}


def curve(q, ticks, blend):
    """Quintic Hermite through all waypoints. Stop on direction reversal."""
    t = np.r_[0, np.cumsum(ticks)] * PERIOD
    slope = np.diff(q, axis=0) / np.diff(t)[:, None]
    v = np.zeros_like(q)
    a, b = slope[:-1], slope[1:]
    v[1:-1] = np.where(a * b > 0, np.sign(a) * np.minimum(abs(a), abs(b)) * blend, 0)
    return BPoly.from_derivatives(t, np.stack([q, v, np.zeros_like(q)], axis=1))


def peaks(path, order):
    """Exact scalar extrema on each quintic piece, including endpoints."""
    from scipy.interpolate import PPoly

    poly = PPoly.from_bernstein_basis(path.derivative(order))
    values = np.abs(poly(path.x)).max(axis=0)
    for j in range(len(values)):
        axis = PPoly(poly.c[:, :, j], poly.x, extrapolate=False)
        roots = axis.derivative().roots(discontinuity=False)
        roots = roots[np.isfinite(roots)]
        if roots.size:
            values[j] = max(values[j], abs(axis(roots)).max())
        # Jerk may jump at knots. Include the end of every preceding piece.
        values[j] = max(
            values[j], abs(axis(np.nextafter(poly.x[1:], poly.x[:-1]))).max()
        )
    return values


def samples(cmd, path, ticks, previous):
    side = cmd["side"]
    panel = np.repeat(np.array(cmd["path"][:1]), int(ticks.sum()) + 1, axis=0)
    panel[:, side] = path(np.arange(len(panel)) * PERIOD)
    if np.max(abs(panel[0] - previous["q"])) >= 0.004:
        raise ValueError("起点与前一回读不符")
    ranges = [[0.69, 0.87], [0.69, 0.87]]
    ranges[side] = cmd["grip"]
    if not all(
        lo <= g <= hi for (lo, hi), g in zip(ranges, previous["g"], strict=True)
    ):
        raise ValueError("夹持回读不符")
    command = dict(
        kind="trajectory",
        side=ARMS[side],
        period_s=PERIOD,
        samples=panel.reshape(len(panel), 12).tolist(),
        grip_ranges=ranges,
    )
    check_shape(command)
    return command


def plan_transit(cmd, previous):
    """Return diagnostics and the actual checked samples for a single transit."""
    side = cmd["side"]
    route = np.asarray(cmd["path"], dtype=float)
    if route.ndim != 3 or route.shape[1:] != (2, 6) or not 2 <= len(route) <= 20:
        raise ValueError("路径形状错误")
    if not np.isfinite(route).all() or side not in (0, 1, "both"):
        raise ValueError("无效的路径或机械臂")
    measured = np.asarray(previous["q"], dtype=float)
    if measured.shape != (2, 6) or not np.isfinite(measured).all():
        raise ValueError("关节回读缺失或无效")
    if cmd["op"] != "segment" or not 0.05 <= cmd["speed"] <= 0.24:
        raise ValueError("缺少已知速度参数")
    delta = np.abs(np.diff(route, axis=0)).max(axis=(1, 2))
    ticks = np.ceil(np.maximum(0.60, 1.875 * delta / cmd["speed"]) / PERIOD).astype(int)
    legacy = float(ticks.sum() * PERIOD + len(ticks) * (0.18 + PERIOD))
    row = dict(段数=len(ticks), 旧脚本秒=round(legacy, 3), 候选秒=None, 差值秒=None)
    active = route if side == "both" else route[:, side]
    margin = np.minimum(active - LIMIT[0], LIMIT[1] - active).min()
    row["最小关节余量rad"] = round(float(margin), 5)
    if margin <= 0.03:
        row["状态"] = "关节余量不足，重规划"
        return row, None
    if side == "both":
        row["状态"] = "双臂单独保留"
        return row, None
    if np.any(route[:, 1 - side] != route[0, 1 - side]):
        raise ValueError("空闲臂目标变化")
    q = route[:, side]
    original = curve(q, ticks, 0)
    try:
        samples(cmd, original, ticks, previous)
    except (Fault, ValueError) as error:
        row["状态"] = str(error)
        return row, None
    distances = abs(np.diff(q, axis=0))
    seconds = ticks[:, None] * PERIOD
    # Reference bounds only, not the manufacturer's dynamic limits.
    acceleration = (10 / sqrt(3) * distances / seconds**2).max(axis=0)
    jerk = (60 * distances / seconds**3).max(axis=0)
    for factor in (0.95, 0.7, 0.45, 0.25, 0.12, 0.06, 0.03, 0.015, 0.0075, 0.0):
        path = curve(q, ticks, factor)
        if np.any(peaks(path, 1) > cmd["speed"] + 1e-9):
            continue
        if np.any(peaks(path, 2) > acceleration + 1e-8) or np.any(
            peaks(path, 3) > jerk + 1e-8
        ):
            continue
        # Bernstein control points bound deviation from the original path continuously.
        bound = float(abs(path.c - original.c).max())
        if bound > 0.003:
            continue
        candidate_command = samples(cmd, path, ticks, previous)
        assert np.allclose(path(path.x), q)
        assert np.allclose(path.derivative()(path.x[[0, -1]]), 0)
        grid = np.arange(ticks.sum() + 1) * PERIOD
        deviation = max(
            np.linalg.norm(fk(side, a)[0] - fk(side, b)[0]) * 1000
            for a, b in zip(original(grid), path(grid), strict=True)
        )
        if deviation > 1.0:
            continue
        candidate = round(ticks.sum() * PERIOD + 0.18 + PERIOD, 3)
        row.update(
            候选秒=candidate,
            差值秒=round(legacy - candidate, 3),
            中间非零速点=int(
                np.sum(np.linalg.norm(path.derivative()(path.x[1:-1]), axis=1) > 1e-6)
            ),
            峰值速度rad_s=round(float(peaks(path, 1).max()), 5),
            采样末端偏差mm=round(float(deviation), 4),
            融合系数=factor,
            状态="仅时间表与格式核对",
        )
        return row, candidate_command
    raise ValueError("无符合参考约束的时间表")


def compare(cmd, previous):
    return plan_transit(cmd, previous)[0]


def main():
    rows = []
    for group, names in CASES.items():
        prior = None
        for line in (
            (LEGACY / f"{group}_stages.jsonl").read_text(encoding="utf8").splitlines()
        ):
            e = json.loads(line)
            if e["event"] != "capture":
                continue
            key = e["name"]
            if key in names:
                cmd = load(LEGACY / f"{key}.command.json")
                row = compare(cmd, prior)
                rows.append(dict(阶段=names[key], 记录=key, **row))
                print(rows[-1])
            prior = e
    assert len(rows) == sum(map(len, CASES.values()))
    with (ROOT / "65_同速动作复核.csv").open(
        "w", encoding="utf-8-sig", newline=""
    ) as f:
        writer = csv.DictWriter(
            f, fieldnames=list(dict.fromkeys(k for r in rows for k in r))
        )
        writer.writeheader()
        writer.writerows(rows)


if __name__ == "__main__":
    main()
