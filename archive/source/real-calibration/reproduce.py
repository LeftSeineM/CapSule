"""Run the offline self-calibration experiments. Output is a new directory, never a live deployment."""

from pathlib import Path
import argparse, subprocess, sys, os, shutil, tempfile, json, hashlib
from datetime import datetime

ROOT = Path(__file__).resolve().parent


def digest(p):
    with p.open("rb") as f:
        return hashlib.file_digest(f, "sha256").hexdigest()


def verify():
    inventory = json.loads((ROOT / "manifest.json").read_bytes())
    bad = []
    for name, expected in inventory["artifacts"].items():
        f = ROOT / name
        if not f.exists() or digest(f) != expected:
            bad.append(name)
    for name, expected in inventory["inputs"].items():
        f = ROOT.parents[1] / name
        if not f.exists() or digest(f) != expected:
            bad.append(name)
    if bad:
        raise RuntimeError("missing/changed " + str(bad[:12]))
    print(
        "verified",
        len(inventory["inputs"]),
        "inputs",
        len(inventory["artifacts"]),
        "artifacts",
    )


def run():
    dest = (
        ROOT.parents[1]
        / ".tmp"
        / ("PROVE自标定复算-" + datetime.now().strftime("%Y%m%d-%H%M%S"))
    )
    dest.mkdir(parents=True)
    for p in [*ROOT.glob("*.py"), ROOT / "landmarks.json", ROOT / "white65.zip"]:
        shutil.copyfile(p, dest / p.name)
    for name in [
        "cross_study",
        "bundle",
        "grid_study",
        "reference_board",
        "depth_audit",
        "motion",
        "active_calibration",
        "maintenance",
        "white_check",
        "profiles",
        "response_twin",
        "markerless",
        "markerless_eval",
        "retry",
        "synthetic",
        "markerless_station",
        "natural_figure",
        "figures",
        "test_selfcal",
    ]:
        subprocess.run([sys.executable, "-B", name + ".py"], cwd=dest, check=True)
    print("new run", dest)


if __name__ == "__main__":
    parser = argparse.ArgumentParser()
    parser.add_argument("--rerun", action="store_true")
    args = parser.parse_args()
    verify()
    if args.rerun:
        run()
