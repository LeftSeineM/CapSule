"""Run the EX001 65 archive replay against its separately versioned Scene."""

import os
from pathlib import Path
import sys


def main(argv=None):
    scene = (
        Path(__file__).resolve().parents[4]
        / "scenes"
        / "sim"
        / "ex001-tower-65"
        / "1.0.0"
        / "replay"
    )
    if not scene.is_dir():
        raise FileNotFoundError(f"EX001 replay Scene not found: {scene}")
    previous = os.environ.get("CAPSULE_REPLAY_DIR")
    os.environ["CAPSULE_REPLAY_DIR"] = str(scene)
    old_argv = sys.argv
    try:
        if argv is not None:
            sys.argv = [sys.argv[0], *argv]
        import player
        player.main()
    finally:
        sys.argv = old_argv
        if previous is None:
            os.environ.pop("CAPSULE_REPLAY_DIR", None)
        else:
            os.environ["CAPSULE_REPLAY_DIR"] = previous


if __name__ == "__main__":
    main()
