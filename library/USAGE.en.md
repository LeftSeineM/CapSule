# Usage entry points and dependency checks

[中文](USAGE.md) · [Library](README.en.md)

Start with the [recommended Skill index](skills.en.md) or [all versions and dependency clues](skill-versions.en.md). The latter links manifests, code, bilingual guides, directories, and evidence for all 95 versions. The machine-readable companion is [usage-index.json](usage-index.json).

Find infrastructure scripts, experimental implementations, helpers, and historical sources through the [full source index](source-assets.en.md). Sources without direct Skill associations also have [use categories](infrastructure-assets.en.md). Search [source-assets.json](source-assets.json) by path, digest, imports, and related_skills, or [infrastructure-assets.json](infrastructure-assets.json) by category.

## Deciding whether an entry is usable

Select an exact version. Read SKILL.en.md and inspect entrypoint, inputs, dependencies, skill_dependencies, preconditions, limitations, and evidence in skill.yaml. Entries may be functions, classes, or scripts requiring documented arguments and context. Experimental packages may require original hosts or platform adapters.

Use the [environment guide](../environments/README.en.md), [platform matrix](../platforms/README.en.md), and [version dependency table](skill-versions.en.md). Static import clues cover Python files inside the version package and the directly declared archive source. Imports may refer to standard-library, third-party, local, original-project, or optional modules. Distribution names may differ from import names. Confirm versions and installation sources against declarations, source context, and supplier documentation.

An empty dependencies list requires further guide and source inspection. Static analysis cannot fully enumerate dynamic imports, external programs, models, SDK services, or site data. Some historical environments need reconstruction. Prepare vendor SDKs, RoboDojo Worker, Isaac Sim/Lab, device configuration, and Scenes as required by each version. Hardware execution additionally requires device identity, session, protection, and calibration checks. Consult version-specific evidence for accepted coverage.

Inspect imports, entrypoint, adaptation, verification, publication, provenance, licensing, and related Skills for infrastructure sources. Source-only entries require further examination of entry points, original module context, arguments, and task state. Begin with offline inspection and adaptation, then record execution results. Four login-related originals have public explanation pages. Users supply their own local credentials.

## Offline starting point

Install Git LFS for media assets.

    git lfs install
    git clone https://github.com/efc-robot/CapSule.git
    cd CapSule
    git lfs pull
    python -m pip install -r requirements-replay.txt
    python -m pip install PyYAML==6.0.1
    python skills/shared/pixel-error/1.0.0/example.py
    python scripts/verify_capsule.py
    python scripts/check_navigation.py

Structural and offline checks cover public hashes, entry declarations, and two offline examples. Navigation checks traverse Markdown links from both homepages and check every Skill version manifest, source entry, and guide. Live SDK integration, original simulator hosts, and full tasks require separate acceptance evidence.

## Agents and maintainers

Read [AGENTS.en.md](../AGENTS.en.md), then the Library. Use catalog.json for recommended versions and usage-index.json for every version and its dependency clues. Inspect the exact guide and evidence. For further development, search source-assets.json and infrastructure categories for source implementations and existing Skill associations. Prepare the environment and contribute a new version with actual validation coverage.

Regenerate indexes in order with python scripts/build_library.py, python scripts/build_source_categories.py, and python scripts/build_usage_index.py. Run python scripts/verify_capsule.py and python scripts/check_navigation.py. See the [contribution guide](../CONTRIBUTING.en.md) for versioning and collaboration.
