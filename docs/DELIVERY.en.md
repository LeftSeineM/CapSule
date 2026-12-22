# CapSule delivery report

[中文完整汇报](DELIVERY.md) · [Repository](https://github.com/efc-robot/CapSule) · [Website](https://leftseinem.github.io/CapSule/) · [Exact file and version manifest](inventory/delivery-files.json)

## Delivered inventory

The main delivery commit is 6d6604b, relative to ba91af7. It changed 1,255 files, adding 1,185 and modifying 70. It added 69 Skill IDs and 72 version packages. The repository currently registers 92 Skill IDs and 95 version packages. The linked manifest lists every changed file and every version.

| Environment | L0 | L1 | L2 | L3 | L4 | Skill IDs |
| --- | ---: | ---: | ---: | ---: | ---: | ---: |
| sim | 4 | 22 | 20 | 8 | 0 | 54 |
| real | 10 | 7 | 4 | 1 | 0 | 22 |
| shared | 9 | 7 | 0 | 0 | 0 | 16 |
| Total | 23 | 36 | 24 | 9 | 0 | 92 |

Recommended-version maturity is one verified, one partial and 90 experimental. Layer totals count distinct IDs through their recommended versions. Historical versions have their own count.

The source Library indexes 728 records, 684 original digests and 44 duplicate copies. Public archive files comprise 724 Python sources and four explanatory placeholders for locally retained login-related originals. Site configuration was redacted in 167 records. After correcting public hashes, 149 original digests link to 89 Skill IDs. Each source record provides provenance, hashes, imports and related capabilities.

The EX001 tower simulation Scene 1.0.0 includes robot and G-gripper models, workbench and blocks, cameras, calibration, replay XML, tracks and archived Isaac comparison data. Two real-workbench profiles record tower and desktop setup requirements. One bilingual archived-replay Experience is formally indexed. Other experience directions remain pending. The website includes 13 Git LFS showcase videos.

## Usage

Read AGENTS.md, the Library guide, catalog.json, the selected SKILL.md, manifest and evidence. Match the platform, state, input units and dependencies before calling an experimental entrypoint.

    git lfs install
    git clone https://github.com/efc-robot/CapSule.git
    cd CapSule
    git lfs pull
    python -m pip install -r requirements-replay.txt
    python skills/shared/pixel-error/1.0.0/example.py
    python scripts/verify.py --scope offline
    python -m pip install PyYAML==6.0.1
    python scripts/verify_capsule.py

capsule search, capsule inspect and library.load remain proposed interfaces. Current discovery uses Markdown and JSON. Contributions use forks and pull requests, reviewed by maintainers. New versions evolve an existing technical route, while distinct approaches use separate Skill IDs.

## Verified coverage

pixel-error@1.0.0 has a checked numerical example. ex001-tower-real2sim-replay@0.1.0 checks 31, 8 and 11 stored endpoints across three tracks, totaling 50. It retains partial status.

Four additional small synthetic cases passed for contact-adjustment flags, valid evidence packets and stale-packet rejection, depth preview conversion, and pen-label pixel error. They retain experimental maturity. See the [supplementary validation record](inventory/delivery-validation.json).

The integrity checker checks 728 public hashes, 95 version entry declarations, source references and evidence files. These checks cover file integrity and declarations. Hardware execution and simulator tasks require separate evidence.

Previous website checks used 1440, 768 and 390 pixel browser viewports in Chinese/English and light/dark settings, with 92 cards and five repository links per card. These were browser-emulated viewports. Physical-phone acceptance remains unrecorded.

## Remaining work

Full equivalence to the local research environment has not been achieved. Isaac Sim/Lab, RoboDojo hosts, vendor SDK binaries, current calibration and full robot tasks were not reconstructed and accepted during this migration. Many packages wrap original sources. Some 0.2.0 SDK and desktop-scan call entrypoints explicitly raise RuntimeError pending a local platform adapter. Some 85 scripts retain original execution-context and research-relative-path dependencies. High-level sources retain internal imports, and a universal version-enforcing execution layer is incomplete.

Bilingual entry documents exist. Some Chinese manifests and guides retain English content, and some English entries retain Chinese source descriptions. Scene and Experience Markdown indices still contain older pending directions. Editorial completion and further capability extraction remain open.

Published 0.1.0 content was edited during the previous delivery to redact device identity. This was an exception to the agreed immutability rule. Earlier commits remain accessible, including earlier identifiers. Current-tree redaction did not purge Git history. Four login-related originals are represented by explanation pages. Table-1000 upstream licensing still requires confirmation, and CapSule-owned terms do not establish upstream redistribution rights.

## Integrity correction accompanying this report

The final whitespace normalization in 6d6604b changed 724 archived Python files after their public hashes had been generated. This follow-up refreshes those 724 hashes and 69 Skill source references, preserves original and superseded public hashes, and regenerates the Library and website data. Source digests associated with Skills increased from 39 to 149. The checker now separates 92 Skill IDs from 95 version packages and reports recommended-version layer counts. The generated catalog retains the existing verified pixel-error status, and L4 candidate indexing no longer depends on untracked local .git files.
