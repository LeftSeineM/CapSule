# CapSule Library

Chinese version: [README.md](README.md).

The Library gives researchers and AI agents access to Skills, Scenes, Experience, and archived source. The Library indexes 728 source records, 684 original SHA-256 digests, and 44 duplicate copies. It includes 724 Python source files and four explanation placeholders. The catalog contains 92 Skills. 149 unique source digests map to 89 Skill IDs, including hash-matched aliases and historical copies. The remaining sources are searchable by path, digest, and imports. Environment and L0-L4 counts are recorded in catalog.json.

## How Skills and infrastructure scripts relate

Versioned capability packages live under skills/ and are discoverable in the [Skill index](skills.en.md). Infrastructure scripts, experimental implementations, helpers, and historical sources live under archive/source/ and are discoverable through the [full source index](source-assets.en.md) and [use categories](infrastructure-assets.en.md). Scripts implement Skills. One Skill may reference multiple source files, and one source file may support multiple Skills. Established associations are recorded in the related_skills field in source-assets.json.

The 535 unique source digests without direct Skill associations remain in the Library. Read the summary, imports, entrypoint, adaptation, verification, provenance, and licensing fields. Check the original module context and target environment before adapting an entry. Preserve provenance when creating a Skill version, and record its validation evidence. Category labels are heuristic and may overlap.

## Index files

Read the [usage and dependency guide](USAGE.en.md) for setup, source adaptation, Agent navigation, and external dependencies. The [all-version index](skill-versions.en.md) lists every version, entry point, declared dependencies, static imports, source, and evidence. [JSON](usage-index.json)

- [Skill index](skills.en.md)
- [Scene index](scenes.en.md), including the 65 technical snapshot with models, scene data, and replay inputs
- [Experience index](experience.en.md)
- [Machine-readable catalog](catalog.json) for Skill manifests, environments, and verification statuses
- [Source asset index](source-assets.en.md) and [source-assets.json](source-assets.json) for original and public hashes, source variants, imports, related Skill versions, and adaptation notes
- [Infrastructure source categories](infrastructure-assets.en.md) groups 535 unique source digests without a direct Skill association by likely use, including motion, grasping, perception, SDK, simulation, task flow, and replay. Categories are heuristic discovery aids, unreviewed item by item, and do not certify callability or validation.

Search by goal, environment, platform, sensor, object, level, status, and tags. Open a Skill manifest and guide before selecting a version. Use the recommended version when its conditions match and record the selected version in the parent Skill.

See how a task can combine and pin specific versions across levels. [Illustrative call tree](../docs/SKILL_TREE.en.md)

## Verification status

The example input for `pixel-error@1.0.0` passed offline verification. `ex001-tower-real2sim-replay@0.1.0` is `partial`, with offline verification of 50 saved endpoints across three archived tracks. Run both checks with `python scripts/verify.py --scope offline`. [Pixel error evidence](../skills/shared/pixel-error/1.0.0/evidence/validation.json) · [Archive replay guide](../skills/sim/ex001-tower-real2sim-replay/0.1.0/SKILL.en.md)

`experimental` marks an experimental version. Source path, entry symbol, and package structure checks cover only those specific items. Consult each version’s evidence for original runtime, hardware, and task-level verification. Entries marked `migration-target` track work still to be migrated.

`capsule search`, `capsule inspect`, and `library.load` are proposed interfaces.
