"""Retrospective measurements. Never talks to a robot or uses future frames for a decision."""
import json
from time import perf_counter
from hashlib import sha256

import numpy as np

from robot import DIMS
from tower_cycle import inventory, ROOT
from tower_offline import task
from tower_signals import depth_patches
from tower_support import PlaceOnSupport, decode_depth, board_surface

OLD = ROOT.parents[1] / ".tmp/sdk-tower/legacy-restart-live"
PREFIX = "65_1216长板_"
SOURCES = {}


def read(path):
    data = path.read_bytes()
    SOURCES[str(path.relative_to(ROOT.parents[1]))] = sha256(data).hexdigest()
    return data


def trial_supports():
    prefix = PREFIX + "抓前_parked"
    _, pieces = inventory(read(ROOT / (prefix+"_head.jpg")),
                          decode_depth(read(ROOT / (prefix+"_depth.bin"))))
    return [part for part in pieces if part["kind"] == "post" and abs(part["center"][1]) < .22]


def prior_supports(name, level):
    data = decode_depth(read(OLD / (name+"_depth.bin")))
    patches = depth_patches(data, level)
    return [dict(center=(np.array(p["center"]) / 1000).tolist(), axis=p["axis"],
                 dims=DIMS["post"], support_z=p["height"]/1000-DIMS["post"][2])
            for p in patches if 530 < p["center"][0] < 800 and abs(p["center"][1]) < 210
            and 30 < p["extent"][0] < 74 and 18 < p["extent"][1] < 50]


def checker(posts, index):
    skill = task()[index]
    if len(posts) != 2 or posts[0]["center"][1]*posts[1]["center"][1] >= 0:
        raise ValueError("missing pair")
    by_side = sorted(posts, key=lambda p: -p["center"][1])
    observed = {name: dict(by_side[int(name.startswith("right"))], placed=True)
                for name in skill.supports}
    observed[skill.part] = dict(dims=DIMS["long" if index == 2 else "short"])
    return PlaceOnSupport(skill, observed, 6)


def evaluate(check, sequence):
    results = {}
    for phase, path in sequence:
        depth = decode_depth(read(path))
        surface = board_surface(depth, check.goal, check.dims)
        # Independent geometry report even where a pre-release rejection would have stopped.
        geometry = check.assess(surface)
        veto = check.check(phase, surface)
        results[phase] = dict(file=path.name, surface=surface, geometry=geometry, checkpoint=veto)
    return dict(goal=check.goal, bases=check.bases, observations=results)


def main():
    trial = checker(trial_supports(), 2)
    recent = evaluate(trial, [
        ("seat", ROOT/(PREFIX+"松手_seated_depth.bin")),
        ("release", ROOT/(PREFIX+"松手_after_release_depth.bin")),
        ("verify", ROOT/(PREFIX+"撤手_parked_depth.bin")),
    ])
    long = evaluate(checker(prior_supports("board3_start", 786), 2), [
        ("seat", OLD/"board3_jseat_depth.bin"), ("verify", OLD/"board3_mwithdraw_depth.bin")])
    short = evaluate(checker(prior_supports("bsync_start", 843), 5), [
        ("seat", OLD/"bs2_teequalize_depth.bin"), ("verify", OLD/"bs2_tgwithdraw_depth.bin")])
    times = []
    raw = read(ROOT/(PREFIX+"松手_seated_depth.bin"))
    for i in range(33):
        start = perf_counter()
        surface = board_surface(decode_depth(raw), trial.goal, trial.dims)
        trial.assess(surface)
        if i >= 3:
            times.append(1000*(perf_counter()-start))
    records = [json.loads(line) for line in read(ROOT/(PREFIX+"松手_run.jsonl")).splitlines()]
    for entry in records:
        if entry["event"] == "snapshot" and entry["label"] in ("seated", "after_release"):
            for camera, suffix in (("head", "jpg"), ("depth", "bin")):
                filename = PREFIX+"松手_"+entry["label"]+"_"+camera+"."+suffix
                assert sha256(read(ROOT/filename)).hexdigest() == entry["frames"][camera]["sha256"]
    reports = dict(failed_long=recent, historical_long=long, historical_short=short)
    for key, result in reports.items():
        print(key, [(k, row["checkpoint"]["action"], row["surface"].get("width_mm"))
                    for k, row in result["observations"].items()])
    obs = recent["observations"]
    assert obs["seat"]["geometry"]["action"] == "align"
    assert obs["release"]["checkpoint"]["action"] == "interrupt"
    assert obs["verify"]["checkpoint"]["action"] == "interrupt"
    assert all(r["observations"]["verify"]["surface"]["status"] == "surface"
               for r in (long, short))
    stats = dict(zip(("p50_ms", "p95_ms"), np.percentile(times, [50, 95]).round(3)))
    print(stats)
    result = dict(source="archived EX001 RGB-D, geometry only", scenes=3, release_authorized=False,
                  timing=dict(**stats, repeat=30, scope="one depth PNG decode + geometry, warm CPU"),
                  reports=reports, sha256=SOURCES)
    (ROOT/"65_1216长板_闭环回放.json").write_text(
        json.dumps(result, ensure_ascii=False, indent=2, allow_nan=False), encoding="utf8")


if __name__ == "__main__":
    main()
