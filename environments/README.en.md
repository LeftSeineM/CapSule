# Environments and dependencies

Chinese: [README.md](README.md).

| Environment | Observed or declared versions | Status |
| --- | --- | --- |
| Archive replay | Python 3.12.7, NumPy 1.26.4, MuJoCo 4.0.1 | Verified; see `requirements-replay.txt` and replay Skill evidence |
| Geometry/compute | NumPy, SciPy, Pillow, OpenCV and others depending on the version and source | Partial import and smoke checks; no unified validated lock |
| Isaac Sim/Lab | Python 3.11, Isaac Lab 2.3.2.post1, Isaac Sim 5.1.0, PyTorch 2.7.0, CUDA 12.8 | Upstream constraints; not installed or verified in this audit |
| RoboDojo | Original worker runtime, SharedSkills, geometry and historical data | External dependencies not bundled in full |
| EX001 vendor SDK | SDK 1.0.9 appears in archived run metadata; not imported here | Calling-layer sources only; no hardware connection |

`environments/isaac-sim.constraints.txt` records upstream constraints. It is not a verified lock. Only archive replay and the `pixel-error` example have documented end-to-end offline evidence at this stage.
