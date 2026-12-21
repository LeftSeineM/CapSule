"""Independent checks on decision evidence and recorded outcomes, offline only."""

import numpy as np
import cv2
from tower_perception import depth_geometry, rectangle, DIMS, Wrist
from tower_study import ROOT, ARCHIVE, PLANS, load, dump, depth_file, samples
from tower_offline import (
    task,
    Execution,
    Timing,
    Lookahead,
    relative_goal,
    board_candidates,
    tool_target,
    temporary_site,
    PHASES,
    COMMON,
    REQUIRED,
    support_geometry,
    chain_check,
    seat_evidence,
    plan_window,
    correction,
)


def assess_after_withdrawal(depth, top, target, dims):
    """Post-hoc presence only. Do not call from the pre-release policy."""
    g = depth_geometry(depth)
    height = g.origin[2] + g.rays[:, :, 2] * depth
    valid = np.abs(height - top - dims[2] * 1000) < 10
    image = cv2.morphologyEx(
        valid.astype(np.uint8), cv2.MORPH_CLOSE, np.ones((4, 4), np.uint8)
    )
    _, labels, stats, _ = cv2.connectedComponentsWithStats(image)
    found = []
    for idx in np.flatnonzero(stats[1:, -1] > 50) + 1:
        mask = valid & (labels == idx)
        if mask.sum() < 50:
            continue
        pts = g.origin[:2] + g.rays[mask, :2] * depth[mask, None]
        center, axis, size = rectangle(pts)
        if np.linalg.norm(center - target) > 60:
            continue
        fraction = np.array(size) / (np.array(dims[:2]) * 1000)
        if np.all((fraction > 0.55) & (fraction < 1.25)):
            found.append(center.tolist())
    return found


def outcomes(cases):
    packets = {
        "left": np.frombuffer(
            (ARCHIVE / "left_middle_done/0.raw").read_bytes(), np.uint16
        ).reshape(400, 640),
        "right": depth_file(ARCHIVE / "legacy-restart-live/board3_zgreturn_depth.bin"),
        "redo": depth_file(ROOT / "65_搭塔准备同步续跑_mainrightredoexit_depth.bin"),
    }
    result = {}
    for name, dep in packets.items():
        seat = cases[name]["seat"]
        sign = 1 if name == "left" else -1
        axis = np.array(seat["board_axis"])
        if axis[1] < 0:
            axis = -axis
        expected = seat["board_center"] + sign * 85 * axis
        result[name] = assess_after_withdrawal(dep, seat["top"], expected, DIMS["post"])
    return result


def context_library(study):
    book = []
    for rec in study["clock"]["paired"]:
        log = "65_" + rec["group"] + "_stages.jsonl"
        book.append(
            dict(
                part="base_board",
                stage=rec["stage"],
                issue=rec["result"],
                summary=f"实测夹距 {rec['span_mm']} mm，双手相对偏差峰值 {rec['peak_mm']} mm。仅作候选排序。",
                source=log,
                scope="65 号长板双臂",
                evidence=rec,
            )
        )
    for name, key, note in [
        ("up", "偏心", "抓持稳定仍可能偏近，按板边复查。"),
        ("redo", "偏心", "改落点后需同时核对夹中偏置。支撑不足先校正。"),
        ("mid", "方向", "夹角和搬运朝向分开检查。"),
        ("right", "历史放稳", "右侧放稳样本，仅有腕图初筛和事后证据。"),
        ("left", "历史放稳", "左侧放稳样本，适用于不同腕姿对照。"),
    ]:
        book.append(
            dict(
                part="left_middle" if name == "left" else "right_middle",
                stage=name,
                issue=key,
                summary=note,
                source="65_搭塔离线验证.json",
                scope="厚柱落在长板",
                evidence=study["cases"][name],
            )
        )
    return book


def retrieve(book, part, issue, limit=2):
    return [r for r in book if r["part"] == part and r["issue"] == issue][:limit]


def cross_check(cases):
    """Separate frame disagreement before board contact from board localization."""
    rows = {}
    for name, (depth, lift, carry, side, height, dims, _), near in samples():
        seat = cases[name]["seat"]
        if near is None or seat["yaw"] > 12:
            continue
        row = {}
        for key, dep, observation in (("lift", depth, lift), ("arrival", near, carry)):
            eye = Wrist(observation, side)
            g = depth_geometry(dep)
            z = g.origin[2] + g.rays[:, :, 2] * dep
            tcp = eye.tcp * 1000
            valid = (z > tcp[2] - 10) & (z < tcp[2] + 6)
            pts = g.origin[:2] + g.rays[valid, :2] * dep[valid, None]
            delta = pts - tcp[:2]
            longitudinal = delta @ (-eye.down)
            keep = (
                (abs(delta @ eye.right) < dims[1] * 300)
                & (longitudinal < 0)
                & (longitudinal > -dims[0] * 1500)
            )
            if keep.sum() < 20:
                continue
            offset = float(np.median(longitudinal[keep]) + dims[0] * 500)
            row[key] = dict(
                n=int(keep.sum()),
                relative_to_tcp=offset,
                difference_from_wrist=seat["in_hand"] - offset,
            )
        row["old_gap"] = abs(seat["arm_projection"] - seat["wrist"])
        row["new_gap"] = abs(seat["direct"] - seat["wrist"])
        rows[name] = row
    return rows


def validate():
    study = load(ROOT / "65_搭塔离线验证.json")
    cases = study["cases"]
    posthoc = outcomes(cases)
    assert posthoc["left"] and posthoc["right"] and not posthoc["redo"]
    assert cases["up"]["seat"]["direct"] < 0 < cases["redo"]["seat"]["direct"]
    assert cases["mid"]["grasp"]["action"] == "旋转对齐"
    assert all("初筛通过" in cases[k]["seat"]["action"] for k in ("left", "right"))
    assert (
        study["structure"]["depth_before"]["upper_board"]
        and not study["structure"]["depth_after"]
    )
    checks = {key: seat_evidence(case["seat"]) for key, case in cases.items()}
    assert list(checks.values()) == [
        "recenter",
        "recenter",
        "rotate",
        "observe",
        "observe",
    ]
    book = context_library(study)
    assert len(retrieve(book, "right_middle", "偏心")) == 2
    dump("65_搭塔经验库.json", book)
    dump("65_搭塔任务图.json", [vars(x) for x in task()])
    timing = Timing()
    timing.add("motion", 0, 4)
    timing.add("plan", 1, 5)
    timing.add("prefetch", 2, 3)
    assert (
        timing.report()["plan_motion_overlap"] == 3 and timing.report()["agent"] is None
    )
    planner = Lookahead(Timing())
    try:
        plan = Execution()
        before = load(PLANS / "restart_board_scene.json")["objects"]
        plan_window(task()[2:], before, planner)
        assert ("base_board", "goal") in planner.pending and (
            "right_middle",
            "goal",
        ) not in planner.pending
        for key in ("right_middle", "left_middle"):
            assert (key, "source") not in planner.pending
        measured = load(PLANS / "upperright_scene.json")["objects"]
        measured["base_board"]["post_span"] = 0.17
        measured["upper_board"]["post_span"] = 0.17
        plan.changed(["base_board", "upper_board"], planner)
        plan_window(task()[3:], measured, planner)
        assert ("right_middle", "goal") in planner.pending and (
            "upper_board",
            "goal",
        ) not in planner.pending
        target = planner.take(("right_middle", "goal"))
        assert np.allclose(
            target["center"], study["structure"]["post_proposal"]["center"]
        )
        assert correction(cases["up"]["seat"])["direction"] == "far"
        assert correction(cases["redo"]["seat"])["direction"] == "near"
        assert seat_evidence({"yaw": None}) == "observe"
        assert seat_evidence(dict(cases["up"]["seat"], direct=np.nan)) == "observe"
        plan = Execution()
        bridge = study["structure"]["depth_proposal"]
        assert support_geometry(bridge, [before["left_base"], before["right_base"]], 3)
        assert not support_geometry(before["upper_board"], [before["left_base"]], 3)
        assert chain_check({}, 0) == ("approach", "refresh")
        for name, case in cases.items():
            plan = Execution(phase="seat")
            plan.queue.popleft()
            plan.queue.popleft()
            plan.queue.popleft()
            plan.accepted.update(("left_base", "right_base", "base_board"))
            if name == "left":
                plan.queue[0], plan.queue[1] = plan.queue[1], plan.queue[0]
            facts = {k: True for k in COMMON}
            facts.update(scene_version=0, seat_review=case["seat"], hold=True)
            assert plan.observe(plan.queue[0].part, "seat", 0, 1, facts) == checks[name]
        plan = Execution()
        grasp = planner.prepare(
            "grasp", ("base_board",), lambda: before["base_board"]["dims"]
        )
        planner.prepare(
            "seat", ("left_base", "right_base"), relative_goal, task()[2], before
        )
        assert np.isfinite(planner.take("seat")["center"]).all()
        plan.changed(["left_base"], planner)
        assert "seat" not in planner.pending and grasp is planner.pending["grasp"][1]
        assert plan.advise("UPDATE", 0) == "stale"
        order = [x.part for x in task()[1:]]
        order[2], order[3] = order[3], order[2]
        assert plan.advise("UPDATE", plan.generation, order, planner) == "UPDATE"
        assert not planner.pending
        assert plan.advise("CONTINUE", plan.generation) == "continue"
        assert plan.advise("INTERRUPT", plan.generation) == "INTERRUPT" and plan.paused
        plan = Execution()
        plan.insert_preparation("upper_board")
        assert plan.queue[0].relation == "stage" and len(plan.queue) == 9
        assert temporary_site(before["upper_board"], list(before.values()), []) is None
        # Test event contracts with boolean fixtures only, never sent to any device.
        plan = Execution()
        for step in task():
            for phase in PHASES:
                state = {
                    k: True
                    for k in (
                        *COMMON,
                        *REQUIRED[phase],
                        "both_held",
                        "synchronized",
                        "both_supported",
                    )
                }
                state["scene_version"] = plan.scene_version
                state["inventory_complete"] = True
                if phase == "seat" and step.part.endswith("_middle"):
                    state["seat_review"] = dict(
                        yaw=0.0,
                        wrist=0.0,
                        direct=0.0,
                        end=30.0,
                        grip_shift=0.0,
                        board_size=[376.0, 66.0],
                    )
                result = plan.observe(
                    step.part, phase, plan.generation, plan.last_stamp + 1, state
                )
                assert result in (*PHASES, "final_review")
        assert not plan.complete({})
        assert plan.complete(
            {
                k: True
                for k in (
                    "all_visible_or_tracked",
                    "all_supports",
                    "boards_stable",
                    "roof_axis",
                    "withdrawn",
                    "stable_after_withdrawal",
                )
            }
        )
        assert len(plan.accepted) == 8
        for issue in (
            "support",
            "release_clear",
            "exit_clear",
            "hold",
            "device",
            "recording",
            "alignment",
        ):
            plan = Execution(phase="seat")
            state = {k: True for k in (*COMMON, *REQUIRED["seat"])}
            state.update({issue: False, "scene_version": 0})
            assert plan.observe("left_base", "seat", 0, 1, state) != "release"
        plan = Execution(phase="release")
        plan.changed(["base_board"], planner)
        assert plan.phase == "seat"
        assert plan.observe(plan.queue[0].part, "release", 0, 1, {}) == "stale"
        plan = Execution(phase="align")
        for idx, action in enumerate(("align", "interrupt")):
            assert (
                plan.observe("left_base", "align", idx, idx, {k: True for k in COMMON})
                == action
            )
        t = np.eye(4)
        t[0, 3] = 0.01
        assert np.isclose(tool_target(np.eye(4), np.eye(4), t)[0, 3], -0.01)
        for part in ("base_board", "upper_board"):
            cfg = before[part]
            options = list(board_candidates(cfg, cfg, [0.54, 0.61, 0.645]))
            assert len(options) > 0 and all(
                opt["separation_mm"] < cfg["dims"][0] * 1000 for opt in options
            )
    finally:
        planner.close()
    dump(
        "65_离线验收.json",
        dict(
            after_withdrawal=posthoc,
            cross_check=cross_check(cases),
            queue="软件事件测试通过",
            checks=checks,
            cases=len(cases),
            available_depth=["up", "redo", "mid"],
            release_permitted=False,
        ),
    )
    print(posthoc)


if __name__ == "__main__":
    validate()
