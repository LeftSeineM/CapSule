"""Offline verification entrypoint for repository checks that can run without hardware."""

import argparse
import json
from pathlib import Path
import subprocess
import sys


ROOT = Path(__file__).resolve().parents[1]


def check_offline():
    commands = [
        [sys.executable, str(ROOT / "skills/shared/pixel-error/1.0.0/example.py")],
        [sys.executable, str(ROOT / "skills/sim/ex001-tower-real2sim-replay/0.1.0/skill.py"), "--verify"],
    ]
    for command in commands:
        result = subprocess.run(command, cwd=ROOT, capture_output=True, text=True)
        print(result.stdout, end="")
        if result.returncode:
            print(result.stderr, file=sys.stderr)
            return False
    return True


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--scope", choices=["offline"], required=True)
    args = parser.parse_args()
    if args.scope == "offline":
        raise SystemExit(0 if check_offline() else 1)


if __name__ == "__main__":
    main()
