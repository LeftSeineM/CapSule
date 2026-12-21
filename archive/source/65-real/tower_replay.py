"""Reproduce the December 13–14 offline checks from archived evidence only."""

import csv
import json
from collections import Counter
import numpy as np

from registration_review import GROUPS
from tower_study import ARCHIVE, ROOT, depth_file, load, read_bgr
from tower_signals import (
    PairMonitor,
    feedback_rate_limit,
    grip_assessment,
    initial_inventory,
    motion_profile,
    parts_at,
    roof_view,
    thin_cap,
    tool_pair,
    wood_alignment,
)

LEGACY = ARCHIVE / "legacy-restart-live"
TAKES = (
    "tower",
    "cont",
    "board2",
    "board3",
    "board4",
    "board5",
    "board6",
    "bsync",
    "bs2",
)
KINDS = ("plan", "diagnose", "execute", "retry_motion", "gap", "wait")


def stage_times(timeline):
    totals = [Counter() for _ in timeline["chapters"]]
    for row in timeline["segments"]:
        if row["kind"] != "end":
            totals[row["chapter"]][row["kind"]] += row["end"] - row["start"]
    assert (
        abs(sum(sum(t.values()) for t in totals) - timeline["wall_span_seconds"]) < 0.01
    )
    return [
        [
            chapter[1],
            *(round(values[k], 3) for k in KINDS),
            round(sum(values.values()) - values["wait"], 3),
        ]
        for chapter, values in zip(timeline["chapters"], totals, strict=True)
    ]


def monitor_log(path):
    """Decide on individual samples before reading the result for comparison."""
    active = {}
    paired = []
    count = 0
    for line in path.read_text(encoding="utf-8-sig").splitlines():
        event = json.loads(line)
        key = event.get("id")
        if event["event"] == "paired_sample":
            if key not in active:
                active[key] = (PairMonitor(), [], {})
            monitor, history, first = active[key]
            decision = monitor.update(event)
            history.append(event)
            if decision != "tracking" and not first:
                first.update(signal=decision, time=event["monotonic"])
        elif event["event"] == "result":
            count += 1
            if key not in active:
                continue
            _, history, first = active.pop(key)
            lead = event["monotonic"] - first["time"] if first else None
            assert lead is None or lead >= 0
            row = dict(
                log=path.name,
                stage=key,
                samples=len(history),
                signal=first.get("signal", "tracking"),
                lead_s=None if lead is None else round(lead, 4),
                receipt="ok" if event["ok"] else event["error"],
                peak_mm=round(
                    1000 * max(np.linalg.norm(r["relative_error"]) for r in history), 3
                ),
            )
            if key == "seliftclear":
                cmd = load(LEGACY / "seliftclear.command.json")
                start, end = (tool_pair(q).mean(axis=0) / 1000 for q in cmd["path"])
                length = np.linalg.norm(end - start)
                last = history[-1]
                progress = (
                    (np.mean(last["tcp"], axis=0) - start) @ (end - start) / length
                )
                proposal = last["u"] + 0.036 / motion_profile(cmd)["duration"]
                capped = feedback_rate_limit(
                    last["u"],
                    proposal,
                    progress,
                    length,
                    np.linalg.norm(last["relative_error"]),
                )
                row.update(
                    length_mm=length * 1000,
                    progress_mm=progress * 1000,
                    phase=last["u"],
                    proposal_36ms=proposal,
                    limited_phase=capped,
                )
            paired.append(row)
    assert not active
    return count, paired


def evidence():
    # The names select saved frames only. No stage result is passed to the algorithms.
    def photo(name, camera="head"):
        return read_bgr(LEGACY / f"{name}_{camera}.jpg")

    def depth(name):
        return depth_file(LEGACY / f"{name}_depth.bin")

    opening = initial_inventory(photo("start"))
    observations = {}
    for name, side, board in (
        ("dcontact", "left", False),
        ("cont_dcontact", "right", False),
        ("board3_bcontact", "right", True),
        ("board3_frightseat", "right", True),
        ("board3_pcenterleft", "left", False),
        ("board3_zarightcenter", "right", False),
        ("bsync_sbsettle", "left", True),
        ("bsync_sbsettle", "right", True),
        ("bs2_ticapcontact", "right", False),
    ):
        observations[name + "_" + side] = wood_alignment(photo(name, side), board)
    depths = {}
    for name, kind, level in (
        ("kplaced", "post", 786),
        ("cont_jretreat", "post", 786),
        ("board3_mwithdraw", "long", 808),
        ("board3_vleftwithdraw", "post", 843),
        ("board3_zgreturn", "post", 843),
        ("bsync_start", "short", 774),
        ("bsync_sdlift", "short", 798),
        ("bs2_tgwithdraw", "short", 864),
        ("bs2_tocapwithdraw", "short", 864),
    ):
        depths[name] = parts_at(depth(name), kind, level)
    support = depths["bs2_tocapwithdraw"]
    cap = (
        thin_cap(depth("bs2_tocapwithdraw"), support[0]) if len(support) == 1 else None
    )
    roof = {}
    for tag in ("trroofcenter", "txroofrealign", "ufroofalignendfaces"):
        roof[tag] = roof_view(photo("bs2_" + tag, "right"))
    for tag in ("ulfinalexit", "umstableview"):
        roof[tag] = roof_view(photo("bs2_" + tag))
    return dict(opening=opening, wrist=observations, depth=depths, cap=cap, roof=roof)


def short_lifts():
    records = []
    for group, close, lift in (
        ("board3", "bowclosefine", "boxliftaligned"),
        ("board4", "chclamp", "cilift"),
        ("board5", "dcclose", "ddlift"),
        ("bsync", "scclose", "sdlift"),
    ):
        pending = None
        for line in (
            (LEGACY / f"{group}_stages.jsonl").read_text(encoding="utf8").splitlines()
        ):
            e = json.loads(line)
            if e["event"] == "capture" and e["name"] == close:
                pending = dict(
                    close=close,
                    lift=lift,
                    grip=e["g"],
                    check=grip_assessment(e["g"], "short"),
                    stamp=e["wall"],
                )
            if e["event"] == "result" and e["id"] == lift:
                assert pending and pending["stamp"] < e["wall"]
                pending.update(receipt="ok" if e["ok"] else e["error"])
                records.append(pending)
                break
    return records


def main():
    times = stage_times(load(ROOT / "65_整塔视频时间轴.json"))
    counts = {}
    checks = []
    for path in [LEGACY / f"{name}_stages.jsonl" for name in TAKES] + [
        ROOT / f"65_{name}_stages.jsonl" for name in GROUPS
    ]:
        counts[path.name], rows = monitor_log(path)
        checks.extend(rows)
    lifts = short_lifts()
    frames = evidence()
    assert len(times) == 8 and sum(counts.values()) == 319
    assert len(lifts) == 4 and all(row["check"] == "test_lift" for row in lifts)
    assert len(checks) == 13 and len(frames["wrist"]) == 9
    expected = {
        "ok": "tracking",
        "paired phase tracking timeout": "stalled",
        "hold changed": "loss_risk",
    }
    assert all(row["signal"] == expected[row["receipt"]] for row in checks)
    result = dict(receipts=counts, paired=checks, short_lifts=lifts, frames=frames)
    (ROOT / "65_整塔分段复核.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False),
        encoding="utf8",
    )
    with (ROOT / "65_整塔八道工序计时.csv").open(
        "w", encoding="utf-8-sig", newline=""
    ) as out:
        writer = csv.writer(out)
        writer.writerow(
            [
                "工序",
                "观察规划与回读秒",
                "排错准备秒",
                "执行秒",
                "纠偏动作秒",
                "录像空档秒",
                "等待回复秒",
                "扣等待后秒",
            ]
        )
        writer.writerows(times)
    print(times)
    print([(r["stage"], r["signal"], r["lead_s"]) for r in checks])


if __name__ == "__main__":
    main()
