"""Reproduce the read-only tower study from existing local files."""

import csv
import json
import re
from time import perf_counter
from pathlib import Path
import numpy as np
import cv2
from scipy.spatial.transform import Rotation
from registration_review import GROUPS
from tower_offline import (
    Execution,
    Timing,
    Lookahead,
    board_candidates,
    relative_goal,
    path_diagnostics,
    access_plan,
    task,
)
from tower_perception import (
    DIMS,
    CAL,
    Wrist,
    compare,
    inspect_grasp,
    in_hand,
    surface_from_depth,
    wrist_pose,
    detect_opening_parts,
)
from robot import TCP, fk, solve

from post_review import ROOT, from_archive, historical_control, read_bgr


def depth_file(path):
    raw = path.read_bytes()
    return cv2.imdecode(np.frombuffer(raw[raw.index(b"\x89PNG") :], np.uint8), -1)


def samples():
    for name in ("up", "redo", "mid"):
        yield name, from_archive(name), depth_file(
            ROOT / f"65_搭塔准备同步续跑_mainright{name}carry_depth.bin"
        )
    yield "left", (*historical_control(), None), None
    path = ROOT.parents[1] / ".tmp/sdk-tower/legacy-restart-live"

    def old(name):
        return (
            read_bgr(path / f"board3_{name}_right.jpg"),
            json.loads((path / f"board3_{name}.result").read_bytes())["joints"],
        )

    depth = depth_file(path / "board3_vleftwithdraw_depth.bin")
    yield "right", (
        depth,
        old("zcrightlift"),
        old("zeseatcenter"),
        "right",
        0.810,
        DIMS["post"],
        (*old("zarightcenter"), 0.794),
    ), None


ARCHIVE = ROOT.parents[1] / ".tmp/sdk-tower"
PLANS = ARCHIVE / "sol65-full-1214-planning"
LABELS = {
    "up": "第一次",
    "redo": "第二次",
    "mid": "第三次",
    "left": "历史左上柱",
    "right": "历史右上柱",
}


def load(path):
    return json.loads(path.read_bytes())


def dump(name, data):
    (ROOT / name).write_text(
        json.dumps(data, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf8"
    )


def audit():
    patterns = {
        "手工像素或采样窗": r"(?:pixels|bounds|corner|\buv\b|band|\bxyz\[\d+:|\[\[\d{3}\.,)",
        "固定位置或偏移": r"offset|trim|\bshift\b|\btower_x\b|\bgoal\s*=|\btarget\s*=|\bdesired_",
        "外部输入或动态替换": r"sys\.argv|\.replace\(|getenv|exec\(",
        "旧状态与文件读取": r"scene.*json|snapshot|read_bytes\(",
        "同步等待或传输": r"sleep\(|\.result\(|sftp|ssh\.|subprocess\.|while True",
        "规划与守卫": r"\.solve\(|_clear\(|require\(|collision|\.fk\(|support_recheck|broken=",
        "模型与重查": r"select\(|\.sense\(|\.observe\(|\.rgbd\(|\.capture\(",
    }
    files = sorted(ARCHIVE.glob("sol65*.py")) + [
        ARCHIVE / "offline65_posts.py",
        ARCHIVE.parent / "cap_board_dual_geom.py",
    ]
    files += [
        ARCHIVE / "legacy-restart-live" / n
        for n in ("legacy_tower_65_sync.py", "paired_feedback65_v2.py")
    ]
    files += [
        ROOT / n
        for n in (
            "client.py",
            "robot.py",
            "vision.py",
            "real_scene.py",
            "servo.py",
            "sdk_observation.py",
            "sdk65_control.py",
            "sdk65_motion.py",
            "sdk65_sol_adaptive.py",
            "sdk65_sol_client.py",
            "sdk65_runtime.py",
            "guarded_tower_executor.py",
            "sdk65_recording.py",
        )
    ]
    files += list(ROOT.glob("*/SKILL.md"))
    with (ROOT / "65_代码审计.csv").open("w", encoding="utf-8-sig", newline="") as f:
        w = csv.writer(f)
        w.writerow(["文件", "核查类型", "命中行号（静态线索）"])
        for p in files:
            lines = p.read_text(encoding="utf-8-sig").splitlines()
            for category, pattern in patterns.items():
                hits = [
                    str(i)
                    for i, line in enumerate(lines, 1)
                    if re.search(pattern, line, re.I)
                ]
                w.writerow(
                    [str(p.relative_to(ROOT.parents[1])), category, " ".join(hits)]
                )
    return len(files)


def clocks():
    failures = []
    windows = []
    summary = []
    paired = []
    for group in GROUPS:
        entries = [
            json.loads(line)
            for line in (ROOT / f"65_{group}_stages.jsonl")
            .read_text(encoding="utf-8-sig")
            .splitlines()
        ]
        results = [e for e in entries if e["event"] == "result"]
        for e in results:
            if not e["ok"]:
                failures.append([group, e["id"], e.get("error")])
        for a, b in zip(results, results[1:]):
            rec = ROOT / f"65_{group}_{b['id']}_回执.json"
            elapsed = load(rec).get("client_elapsed_s") if rec.exists() else None
            span = b["monotonic"] - a["monotonic"]
            windows.append(
                [
                    group,
                    a["id"],
                    b["id"],
                    span,
                    elapsed,
                    None if elapsed is None else span - elapsed,
                ]
            )
        summary.append(
            [
                group,
                len(results),
                round(results[-1]["monotonic"] - results[0]["monotonic"], 2),
            ]
        )
        for key in dict.fromkeys(
            e["id"] for e in entries if e["event"] == "paired_sample"
        ):
            log = [
                e for e in entries if e["event"] == "paired_sample" and e["id"] == key
            ]
            grips = np.asarray([e["grip"] for e in log])
            sep = np.linalg.norm(np.subtract(*log[0]["tcp"]))
            err = max(np.linalg.norm(e["relative_error"]) for e in log)
            result = next((e for e in results if e["id"] == key), {})
            paired.append(
                dict(
                    group=group,
                    stage=key,
                    samples=len(log),
                    span_mm=round(sep * 1000, 2),
                    min_grip=grips.min(0).round(4).tolist(),
                    peak_mm=round(err * 1000, 2),
                    result=result.get(
                        "error", "回执完成" if result.get("ok") else "缺回执"
                    ),
                )
            )
    with (ROOT / "65_历史分段计时.csv").open(
        "w", encoding="utf-8-sig", newline=""
    ) as f:
        w = csv.writer(f)
        w.writerow(
            ["来源", "上次回执", "当前回执", "间隔秒", "提交至回执秒", "区间差额秒"]
        )
        w.writerows(windows)
    return dict(failures=failures, groups=summary, paired=paired)


def check_fk():
    errors = []
    for p in sorted(ARCHIVE.glob("*/meta.json")):
        d = load(p)
        for side, key, base in (
            ("left", "leftflange", "leftbase"),
            ("right", "flange", "armbase"),
        ):
            if key not in d or base not in d:
                continue
            if (
                np.linalg.norm(
                    np.subtract(d[base][0], CAL["base"][int(side == "right")])
                )
                > 0.001
            ):
                continue
            tcp = wrist_pose(d["joints"], side)[0]
            t, q = d[key]
            errors.append(
                np.linalg.norm(tcp - t - Rotation.from_quat(q).apply(TCP)) * 1000
            )
    return dict(n=len(errors), quantiles=np.percentile(errors, [50, 95, 100]).tolist())


def structure():
    before = load(PLANS / "restart_board_scene.json")["objects"]
    after = load(PLANS / "upperright_scene.json")["objects"]
    board = task()[2]
    live_depth = depth_file(ROOT / "65_搭塔重跑_frontrightexit_depth.bin")
    measured = detect_opening_parts(live_depth, 0.756)
    if (
        len(measured["post"]) != 2
        or len(measured["short"]) != 1
        or len(measured["long"]) != 1
    ):
        raise ValueError("底柱或板件候选不明确")
    bases = sorted(measured["post"], key=lambda p: -p["center"][1])
    seen = dict(
        left_base=bases[0],
        right_base=bases[1],
        base_board=measured["long"][0],
        upper_board=measured["short"][0],
    )
    proposed = relative_goal(board, seen)
    proposed["dims"] = DIMS["long"]
    measured_block = access_plan({"upper_board": seen["upper_board"]}, proposed)
    later = depth_file(ROOT / "65_搭塔准备同步续跑_mainnewsurvey_depth.bin")
    short = detect_opening_parts(later, 0.756)["short"]
    if len(short) != 1:
        raise ValueError("短板不唯一")
    surface, height = surface_from_depth(later, 0.814, DIMS["long"])
    deck = dict(
        center=surface.center / 1000,
        axis=surface.along,
        dims=DIMS["long"],
        support_z=height / 1000 - DIMS["long"][2],
    )
    measured_after = access_plan({"upper_board": short[0]}, deck)
    goal = relative_goal(board, before)
    moved = load(PLANS / "restart_board_shift.json")
    planned = dict(
        before["base_board"],
        center=np.add(before["base_board"]["center"][:2], moved),
        support_z=goal["support_z"],
    )
    remaining = {
        k: v for k, v in before.items() if k not in (*board.supports, board.part)
    }
    blocked = access_plan(remaining, planned)
    updated = access_plan({"upper_board": after["upper_board"]}, after["base_board"])
    ordered = Execution()
    ordered.accepted.update(board.supports)
    ordered.queue.popleft()
    ordered.queue.popleft()
    for name in measured_block:
        if name in [step.part for step in ordered.queue]:
            ordered.insert_preparation(name)
    pair = relative_goal(task()[3], after, span=0.17)
    # The next target is only a proposal until the first post is observed stable.
    grips = list(board_candidates(before["base_board"], goal, [0.54, 0.61, 0.645]))
    template = load(PLANS / "restart_board_full.json")
    diagnostic = path_diagnostics(template)
    check = []
    for arm, q in enumerate(np.asarray(template)[-1]):
        t, r = fk(arm, q)
        follow = solve(arm, t, r, q + 0.001)
        check.append(float(np.linalg.norm(fk(arm, follow)[0] - t) * 1000))
    return dict(
        blocked=blocked,
        after=updated,
        known=len(before),
        next_step=vars(ordered.queue[0]),
        depth_before=measured_block,
        depth_after=measured_after,
        depth_candidates=measured,
        depth_proposal=proposed,
        observed_short=short[0],
        bridge=goal,
        post_proposal=pair,
        paired=grips,
        path=diagnostic,
        ik_roundtrip_mm=check,
    )


def run_case(args, near, timer, planner, key):
    depth, lift, carry, side, height, dims, before = args
    # The archived lift depth is available only once the lift has happened.
    with timer.measure("cv"):
        pick = inspect_grasp(before, side, dims) if before else {"action": "无闭爪前帧"}
    planner.prepare(
        key, ["board", "capture"], surface_from_depth, depth, height, DIMS["long"]
    )
    with timer.measure("cv"):
        off = in_hand(Wrist(lift, side), dims)
    board = planner.take(key)
    with timer.measure("cv"):
        seat = compare(board, off, lift, carry, side, dims, near)
    return dict(grasp=pick, seat=seat)


def benchmark():
    from post_review import review

    items = list(samples())
    perf = []
    cases = {}
    timer = Timing()
    planner = Lookahead(timer)
    try:
        for name, args, near in items:
            cases[name] = run_case(args, near, timer, planner, name)
        for repeat in range(11):
            for name, args, near in items[:3]:
                d, l, c, s, h, m, b = args
                if repeat % 2:
                    previous = perf_counter()
                    review(*args)
                    prior_time = perf_counter() - previous
                start = perf_counter()
                pick = inspect_grasp(b, s, m)
                t1 = perf_counter()
                sf = surface_from_depth(d, h, DIMS["long"])
                offsets = in_hand(Wrist(l, s), m)
                t2 = perf_counter()
                seat = compare(sf, offsets, l, c, s, m, near)
                end = perf_counter()
                planner.invalidate("capture")
                other_start = perf_counter()
                result = run_case(args, near, timer, planner, name)
                duration = perf_counter() - other_start
                if not repeat % 2:
                    previous = perf_counter()
                    review(*args)
                    prior_time = perf_counter() - previous
                assert (
                    result == cases[name]
                    and seat == result["seat"]
                    and pick == result["grasp"]
                )
                if repeat:
                    perf.append(
                        [
                            repeat,
                            name,
                            *[
                                round(v * 1000, 3)
                                for v in (
                                    t1 - start,
                                    t2 - t1,
                                    end - t2,
                                    end - start,
                                    duration,
                                    prior_time,
                                )
                            ],
                        ]
                    )
    finally:
        planner.close()
    with (ROOT / "65_复核新版计时.csv").open(
        "w", encoding="utf-8-sig", newline=""
    ) as f:
        w = csv.writer(f)
        w.writerow(
            [
                "重复",
                "样本",
                "抓前ms",
                "试抬与板面ms",
                "到板相对复核ms",
                "串行ms",
                "并行ms",
                "旧版同机ms",
            ]
        )
        w.writerows(perf)
    prior = list(
        csv.reader((ROOT / "65_上柱离线CPU计时.csv").open(encoding="utf-8-sig"))
    )[1:]
    stats = np.percentile(np.array([p[2:] for p in perf]), [50, 95], axis=0)
    return dict(
        cases=cases,
        stats=stats.tolist(),
        old=np.percentile([float(p[-1]) for p in prior], [50, 95]).tolist(),
        measured=timer.report(),
    )


if __name__ == "__main__":
    data = dict(
        audit=audit(),
        clock=clocks(),
        fk=check_fk(),
        structure=structure(),
        **benchmark(),
    )
    dump("65_搭塔离线验证.json", data)
    print(data["stats"], data["fk"], data["structure"]["blocked"], data["audit"])
