"""Discrete audit of archived kinematics only. Never a motion certificate."""

import sys
from time import perf_counter

import numpy as np
from scipy.spatial import cKDTree

from tower_study import PLANS, ROOT, load, dump
from robot import LIMIT, TCP, fk, solve

sys.path[:0] = [str(ROOT.parents[1] / "xr-nut-assembly-fork"), str(PLANS.parent)]
from offline65_posts import geometry, mesh


def arm_models():
    geometry.m = load(PLANS / "front_snapshot/meta.json")
    return [geometry.Arm(s, k) for s, k in (("left", "leftbase"), ("right", "armbase"))]


def samples(path, openings):
    for i, (q1, q2) in enumerate(zip(path, path[1:])):
        count = max(
            2,
            int(np.ceil(np.max(abs(q1 - q2)) / 0.04)),
            int(np.ceil(np.max(abs(openings[i] - openings[i + 1])) / 0.04)),
        )
        for fraction in np.linspace(0, 1, count, endpoint=False):
            yield q1 + (q2 - q1) * fraction, openings[i] + (
                openings[i + 1] - openings[i]
            ) * fraction
    yield path[-1], openings[-1]


def screen(arms, path, opening, scene, exclude, fast=True):
    floor = scene["floor"]
    min_floor = min_interarm = np.inf
    blocked = set()
    count = 0
    max_fk_delta = 0.0
    for pair, widths in samples(path, opening):
        count += 1
        if np.any(pair < LIMIT[0]) or np.any(pair > LIMIT[1]):
            blocked.add("关节边界")
        points = []
        for i, (arm, q, width) in enumerate(zip(arms, pair, widths, strict=True)):
            tool = geometry.pt(arm.fk(q)[0], TCP)
            max_fk_delta = max(max_fk_delta, np.linalg.norm(fk(i, q)[0] - tool))
            cloud = mesh(arm, q, width)
            points.append(cloud)
            over = cloud[(cloud[:, 0] > 0.36) & (np.abs(cloud[:, 1]) < 0.62)]
            if len(over):
                min_floor = min(min_floor, over[:, 2].min() - floor)
            for name, obj in scene["objects"].items():
                if name in exclude:
                    continue
                axis = np.array(obj["axis"][:2])
                axis = axis / np.linalg.norm(axis)
                z = obj["support_z"]
                band = cloud[
                    (cloud[:, 2] > z + 0.001)
                    & (cloud[:, 2] < z + obj["dims"][2] + 0.006)
                ]
                xy = (band[:, :2] - obj["center"][:2]) @ np.array(
                    [axis, [-axis[1], axis[0]]]
                ).T
                if np.any(
                    np.all(abs(xy) < np.array(obj["dims"][:2]) / 2 + 0.006, axis=1)
                ):
                    blocked.add(name)
        # The box gap is a lower bound, so only overlapping envelopes need a tree.
        first, second = points
        if fast:
            gap = np.maximum(
                np.maximum(first.min(0) - second.max(0), second.min(0) - first.max(0)),
                0,
            )
            if np.linalg.norm(gap) >= 0.024:
                min_interarm = min(min_interarm, np.linalg.norm(gap))
                continue
        min_interarm = min(min_interarm, cKDTree(first).query(second)[0].min())
    if min_floor < 0.008:
        blocked.add("桌面余量")
    if min_interarm < 0.024:
        blocked.add("臂间余量")
    return dict(
        samples=count,
        min_floor_mm=round(min_floor * 1000, 2),
        arm_gap_bound_mm=round(min_interarm * 1000, 2),
        conflicts=sorted(blocked),
        fk_delta_mm=round(max_fk_delta * 1000, 4),
    )


def run():
    arms = arm_models()
    before = load(PLANS / "restart_board_scene.json")
    path = np.asarray(load(PLANS / "restart_board_full.json"))
    start = perf_counter()
    for pair in path:
        for side, q in enumerate(pair):
            target, rot = fk(side, q)
            solution = solve(side, target, rot, q + 0.001)
            assert np.linalg.norm(fk(side, solution)[0] - target) < 0.0015
    ik = perf_counter() - start
    start = perf_counter()
    approach = screen(
        arms, path[:4], np.tile([0.77, 0.75], (4, 1)), before, {"base_board"}
    )
    carry = screen(
        arms,
        path[3:],
        np.tile([0.48, 0.465], (len(path) - 3, 1)),
        before,
        {"base_board"},
    )
    # The actual opening cannot be certified from a later scene. Reuse the proposed placement only.
    board = before["objects"]["base_board"]
    shift = load(PLANS / "restart_board_shift.json")
    board.update(
        center=np.add(board["center"][:2], shift).tolist(),
        support_z=before["floor"] + 0.038,
    )
    release = screen(
        arms,
        np.array([path[-1], path[-1]]),
        np.array([[0.48, 0.465], [0.79, 0.79]]),
        before,
        set(),
    )
    opened = screen(arms, path[-1:], np.array([[0.79, 0.79]]), before, set())
    elapsed = perf_counter() - start
    start = perf_counter()
    original = load(PLANS / "restart_board_scene.json")
    baseline = [
        screen(
            arms,
            path[:4],
            np.tile([0.77, 0.75], (4, 1)),
            original,
            {"base_board"},
            False,
        ),
        screen(
            arms,
            path[3:],
            np.tile([0.48, 0.465], (len(path) - 3, 1)),
            original,
            {"base_board"},
            False,
        ),
        screen(
            arms,
            np.array([path[-1], path[-1]]),
            np.array([[0.48, 0.465], [0.79, 0.79]]),
            before,
            set(),
            False,
        ),
        screen(arms, path[-1:], np.array([[0.79, 0.79]]), before, set(), False),
    ]
    baseline_time = perf_counter() - start
    for fast, full in zip((approach, carry, release, opened), baseline, strict=True):
        assert (
            fast["conflicts"] == full["conflicts"]
            and fast["arm_gap_bound_mm"] <= full["arm_gap_bound_mm"]
        )
    report = dict(
        approach=approach,
        carry=carry,
        opening=release,
        opened=opened,
        ik_wall=ik,
        collision_wall=elapsed,
        full_search_wall=baseline_time,
        reference=baseline,
        scope="历史候选离散采样。开爪至 0.79 rad 为假设。原场景仅有七件，未覆盖线束、整段连续扫掠和实际载荷。",
        certified=False,
    )
    dump("65_长板离线几何.json", report)
    print(report)


if __name__ == "__main__":
    run()
