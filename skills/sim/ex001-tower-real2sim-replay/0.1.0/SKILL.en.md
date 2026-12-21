# EX001 Tower Real2Sim Archive Replay 0.1.0

Chinese: [SKILL.md](SKILL.md).

## Purpose

Reads the separately versioned EX001 65 Scene and replays archived trajectories in MuJoCo. `--verify` checks every saved endpoint on all three tracks. Interactive mode supports track and event selection, playback and stepping.

## Entry

From the repository root:

```text
python skills/sim/ex001-tower-real2sim-replay/0.1.0/skill.py --verify
python skills/sim/ex001-tower-real2sim-replay/0.1.0/skill.py --track 3 --event 7
```

The second command needs a graphical desktop. `python example.py` from this version directory runs offline verification.

## Dependencies and data

Requires Python, NumPy and MuJoCo; interactive use also needs MuJoCo Viewer. Scene data is in `scenes/sim/ex001-tower-65/1.0.0/replay/`. `source/` preserves trajectory construction, comparison, rendering and Isaac Sim replay scripts. The Isaac portion requires its original Isaac Lab and GPU environment and was not rerun by the current verification.

## Verification boundary

Verified: the audit environment loaded the scene with NumPy and MuJoCo and checked all saved endpoints on the three tracks. The interactive window and original Isaac Sim host were not rerun. This is kinematic playback of archived trajectories, not a new dynamics solve or independent hardware validation.
