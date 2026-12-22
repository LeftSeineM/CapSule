"""Check homepage reachability of Skill versions, source assets, and setup guides."""
from pathlib import Path
from urllib.parse import unquote
import json
import yaml

root = Path(__file__).resolve().parents[1]
catalog = json.loads((root / 'library/catalog.json').read_text(encoding='utf-8'))
sources = json.loads((root / 'library/source-assets.json').read_text(encoding='utf-8'))
infra = json.loads((root / 'library/infrastructure-assets.json').read_text(encoding='utf-8'))
errors = []
visited = set()
linked_files = set()
todo = ['README.md', 'README.en.md']
while todo:
    relative = todo.pop()
    if relative in visited:
        continue
    visited.add(relative)
    path = root / relative
    content = path.read_text(encoding='utf-8')
    for segment in content.split('](')[1:]:
        target = segment.split(')', 1)[0].split('#', 1)[0]
        if not target or target.startswith(('http:', 'https:', 'mailto:')):
            continue
        candidate = (path.parent / unquote(target)).resolve()
        if not candidate.exists():
            errors.append(f'{relative} -> {target}')
        elif candidate.is_file() and candidate.is_relative_to(root):
            name = candidate.relative_to(root).as_posix()
            linked_files.add(name)
            if candidate.suffix == '.md':
                todo.append(name)

missing_guides = []
empty_dependencies = []
manifest_count = 0
for manifest in (root / 'skills').glob('*/*/*/skill.yaml'):
    manifest_count += 1
    doc = yaml.safe_load(manifest.read_text(encoding='utf-8'))
    if manifest.relative_to(root).as_posix() not in linked_files:
        errors.append(f'version manifest not reachable: {manifest.relative_to(root)}')
    for guide in ['SKILL.md', 'SKILL.en.md']:
        if not manifest.with_name(guide).is_file():
            missing_guides.append(str(manifest.with_name(guide).relative_to(root)))
    if not doc.get('dependencies'):
        empty_dependencies.append(doc['id'])
    for evidence in doc.get('evidence', []):
        if not (manifest.parent / evidence).is_file():
            errors.append(f'missing evidence {manifest.parent / evidence}')

for skill in catalog['skills']:
    for key in ['manifest', 'code', 'spec_zh', 'spec_en', 'evidence']:
        target = skill.get(key)
        if target and not (root / 'library' / target).is_file():
            errors.append(f'catalog missing {skill["id"]} {key} {target}')
    target = (root / 'library' / skill['manifest']).resolve().relative_to(root).as_posix()
    if target not in linked_files:
        errors.append(f'manifest not reachable from Markdown: {target}')

all_digests = {row['original_sha256'] for row in sources['source_files']}
linked = {row['original_sha256'] for row in sources['source_files'] if row['related_skills']}
classified = {row['original_sha256'] for row in infra['assets']}
if classified != all_digests - linked:
    errors.append('infrastructure categories do not match unlinked source digests')
if linked & classified:
    errors.append('infrastructure categories include already linked digests')
for row in sources['source_files']:
    if row['public_path'] not in linked_files:
        errors.append(f'source not reachable from Markdown: {row["public_path"]}')

report = dict(
    reachable_markdown=len(visited), skill_ids=len(catalog['skills']),
    version_packages=manifest_count, source_records=len(sources['source_files']),
    unique_source_digests=len(all_digests), skill_linked_digests=len(linked),
    classified_unlinked_digests=len(classified), missing_guides=missing_guides,
    empty_dependency_declarations=empty_dependencies, broken_links=errors,
)
print(json.dumps(report, ensure_ascii=False, indent=2))
if errors or missing_guides:
    raise SystemExit(1)
