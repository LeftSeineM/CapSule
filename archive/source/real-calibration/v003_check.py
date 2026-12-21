"""Read-only suitability and recovery check. No live SDK access or calibration writes."""

from v003_audit import profile, LOCK
from datasets import *
import argparse

PREVIOUS = {
    "v001": (
        "v001_冻结.zip",
        "a0a61fb15b6585f17d14596bc61fd37e63da60cffd6baa8ccc9a56ab3c056d45",
    ),
    "v002": (
        "v002_冻结.zip",
        "ac48cadd133066e06aac31fb7de5623f2e30ab4a5dd9ae520a5abb8f7e7805ea",
    ),
}


def baseline(name):
    if name not in PREVIOUS:
        raise ValueError("no approved baseline")
    f, h = PREVIOUS[name]
    path = ROOT / f
    if digest(path) != h:
        raise ValueError("snapshot modified")
    with zipfile.ZipFile(path) as z:
        if z.testzip() is not None:
            raise ValueError("invalid snapshot")
    return dict(
        file=f,
        version=name,
        verified_hash=h,
        scope="nominal reference" if name == "v001" else "offline comparison",
        physical_release=False,
    )


def restore(name, folder):
    info = baseline(name)
    out = Path(folder).resolve()
    if out.exists():
        raise FileExistsError("restore only to a fresh path")
    with zipfile.ZipFile(ROOT / info["file"]) as z:
        if any(not (out / f).resolve().is_relative_to(out) for f in z.namelist()):
            raise ValueError("archive path")
        z.extractall(out)
    return info


def quick_report():
    candidate = profile()
    data = load(ROOT / "v003_result.json")
    if data["candidate_hash"] != LOCK:
        raise ValueError("candidate changed")
    r = data["v003_static"]
    rows = r["rows"][:5]
    if r["identity"]["serial"] != candidate["serial"]:
        raise ValueError("identity")
    return dict(
        serial=candidate["serial"],
        candidate=candidate["version"],
        version_sha=LOCK,
        mode="offline",
        verdict=data["test"]["verdict"],
        reasons=sorted(set(k for row in rows for k in row["reasons"])),
        physical_release=False,
        default_reference=baseline("v001"),
        diagnostics=baseline("v002"),
    )


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--restore", choices=["v001", "v002"])
    ap.add_argument("--to", type=Path)
    opt = ap.parse_args()
    if bool(opt.restore) != bool(opt.to):
        ap.error("specify both --restore and --to")
    print(
        json.dumps(
            restore(opt.restore, opt.to) if opt.restore else quick_report(), indent=2
        )
    )
