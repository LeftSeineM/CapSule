"""Recompute visual disagreements without connecting to hardware. No actions.
Run next to the December 19 archives. Prints results as JSON, writes nothing.
"""

import sys, json, zipfile, hashlib, time
from pathlib import Path
import numpy as np

HERE = Path(__file__).resolve().parent
ROOT = HERE.parents[1]
sys.path[:0] = [
    str(ROOT / ".tmp/cap_cv"),
    str(ROOT / ".tmp"),
    str(ROOT / ".tmp/sdk-tower"),
]
from board65 import SIDES, SERIAL, DIMS, decode_depth
from vision_bias65 import WristRegistration
from height_scale65 import correct
from align_vision import image_measure, grasp_review, grasp_candidate
from align_multiview import recover
from align_contact import contact_veto
from replay_localization65 import positions
from robot import fk
from collections import Counter
from tower_cycle import revision


def read(name):
    return json.loads((HERE / name).read_bytes())


def images(z, r):
    return {
        k: z.read("media/" + name.replace(chr(92), "/"))
        for k, name in r["files"].items()
    }


def load(z, row, index, refs):
    raw = images(z, row)
    pk = index.get(row["id"])
    j = positions(row["state"])
    top = refs[row["group"]]["board"]["support_z"] + 0.020
    if pk:
        for k, v in j.items():
            if abs(pk["state"]["positions"][k] - v) > 1e-5:
                raise ValueError("state mismatch")
        j = pk["state"]["positions"]
    meas = {s: image_measure(raw[s], j, s, top, "long") for s in SIDES}
    fusion = recover(
        meas, raw, decode_depth(raw["depth"]), j, SIDES, top, "long", retain_edges=True
    )
    ctx = dict(
        serial=SERIAL,
        session=pk["session"] if pk else None,
        scene_id=str(row["group"]),
        source="archive",
    )
    binding = dict(
        part="base_board",
        phase="approach",
        scene_id=ctx["scene_id"],
        scene_version=0,
        session=ctx["session"],
    )
    return ctx, binding, pk, raw, meas, fusion, top


def review(z, reg, row, index, refs):
    ctx, b, pk, raw, meas, f, top = load(z, row, index, refs)
    previous = grasp_review(meas, DIMS["long"])
    out = dict(
        id=row["id"],
        group=row["group"],
        initial=previous["action"],
        fusion_before=f.get("reason", "agreement"),
        contact_veto=contact_veto(meas)["adjust"],
        authorized=False,
    )
    if not pk:
        reg.reset()
        out.update(status="no_verified_packet")
        return out
    # Offline historical replay, unknown live safety state. Motion dispatch is unavailable.
    t = time.perf_counter()
    info = reg.review(ctx, b, pk, raw, meas, f, top, archive=True)
    out["registration_ms"] = (time.perf_counter() - t) * 1000
    out.update(info)
    if previous["action"] == "observe" and info["status"] == "lateral_candidate":
        proposal = grasp_candidate(
            f["measurements"], info["review"], DIMS["long"], pk["state"]["q"]
        )
        out["proposal"] = proposal
        out["delta_tcp_mm"] = [
            (
                fk(i, np.array(proposal["end"][i]))[0]
                - fk(i, np.array(proposal["start"][i]))[0]
            )
            * 1000
            for i in range(2)
        ]
    return out


def heights():
    out = {}
    with zipfile.ZipFile(HERE / "65_标高_复算.zip") as z:
        res = json.loads(z.read("result.json"))
        manifest = json.loads(z.read("SHA256.json"))
        for phase in ("h1", "h2", "h3"):
            path = phase + "/records.json"
            records = json.loads(z.read(path))["records"]
            out[phase] = {}
            for side in SIDES:
                seq = []
                for r in records:
                    m = r["frames"][side]
                    file = phase + "/" + m["file"]
                    raw = z.read(file)
                    assert (
                        hashlib.sha256(raw).hexdigest() == manifest[file] == m["sha256"]
                    )
                    assert r["session"] == records[0]["session"]
                    seq.append((m["stamp_s"], r["state"]["positions"], raw))
                item = correct(side, seq, serial=res["serial"], session=r["session"])
                if phase == "h2":
                    actual = res["profile"][side]["actual_change_mm"]
                    item.update(
                        fk_change_mm=actual,
                        raw_error_mm=abs(item["raw_change_mm"] - actual),
                        corrected_error_mm=abs(item["change_mm"] - actual),
                    )
                out[phase][side] = item
    return out


def run():
    idx = read("65_纠偏_帧索引.json")
    reg = WristRegistration()
    rows = []
    with zipfile.ZipFile(HERE / "65_定位_复现.zip") as z:
        data = json.loads(z.read("eval.json"))
        refs = json.loads(z.read("refs.json"))
        for r in data:
            if "depth" not in r["files"]:
                reg.reset()
                continue
            rows.append(review(z, reg, r, idx, refs))
    eligible = [r for r in rows if r["id"] in idx]
    conflicts = [r for r in eligible if r["fusion_before"] == "wrist_conflict"]
    reduced = [
        r for r in conflicts if r["status"] in ("registered", "lateral_candidate")
    ]
    dist = lambda x: abs(x[0] - x[1])
    spread = lambda key: float(np.median([dist(x[key]) for x in reduced]))
    summary = dict(
        archived=len(data),
        depth=len(rows),
        old_fusion=Counter(x["fusion_before"] for x in rows),
        traceable=len(eligible),
        traceable_sessions=len(set(p["session"] for p in idx.values())),
        conflicts=len(conflicts),
        visual_consistent=len(reduced),
        candidate_frames=[r["id"] for r in rows if "proposal" in r],
        before_median_mm=spread("raw_mm"),
        after_median_mm=spread("corrected_mm"),
        extra_compute_ms=np.percentile(
            [r["registration_ms"] for r in eligible], [50, 95]
        ),
        old_observe=sum(r["initial"] == "observe" for r in conflicts),
        paired_observe_residuals=sum(r["initial"] == "observe" for r in reduced),
    )
    return dict(
        summary=summary,
        rows=rows,
        high=heights(),
        revision=revision(),
        mode="offline_only",
    )


if __name__ == "__main__":
    print(
        json.dumps(
            run(),
            ensure_ascii=False,
            indent=1,
            default=lambda x: np.asarray(x).tolist(),
            allow_nan=False,
        )
    )
