# Replay and archived assets

Chinese: [REPLAYS.md](REPLAYS.md).

Replay is a reusable research asset, organized within the existing three families:

- A replay executable is a Skill, such as `ex001-tower-real2sim-replay@0.1.0`.
- Models, scene, tracks, observations and recordings are versioned inputs in a Scene.
- What the replay establishes, its limits and the meaning of differences belong to Experience and Skill evidence.

The example Scene stores data in `scenes/sim/ex001-tower-65/1.0.0/replay/`; the Skill loads it from there and does not embed another copy.

```text
python -m pip install -r requirements-replay.txt
python scripts/verify.py --scope offline
python skills/sim/ex001-tower-real2sim-replay/0.1.0/skill.py --verify
```

`--verify` checks saved endpoints without hardware. `--track` and `--event` select interactive replay when a graphical desktop is available.

Scripts may all be preserved, but by responsibility. Cohesive modules can form one L2/L3 Skill with internal dependencies. Only a reusable unit with an independent interface and verification should become its own lower-level Skill. Historical snapshots are deduplicated by digest; experimental variants preserve provenance instead of inflating the Skill count.
