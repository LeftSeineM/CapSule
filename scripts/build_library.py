"""Regenerate the searchable library from immutable skill manifests and the source inventory."""
from collections import Counter, defaultdict
from pathlib import Path
import ast
import hashlib
import json
from urllib.parse import quote
import yaml

ROOT = Path(__file__).resolve().parents[1]
LIBRARY = ROOT / 'library'


def save(path, value):
    path.write_text(value.rstrip() + '\n', encoding='utf-8', newline='\n')


def data(path):
    return json.loads(path.read_text(encoding='utf-8'))


def emit(path, value):
    save(path, json.dumps(value, ensure_ascii=False, indent=2))


def cell(s):
    return str(s).replace('|', '&#124;').replace('\n', ' ')


def link(path, label):
    return f'[{cell(label)}]({path})'
def main():
    catalog = data(LIBRARY / 'catalog.json')
    previous = {(x['environment'], x['id']): x for x in catalog['skills']}
    versions = defaultdict(list)
    released_ids={'ex00165-vendor-control-motion','ex00165-vendor-sdk-service','ex00185-desktop-scan-toolkit'}
    for path in sorted((ROOT / 'skills').glob('*/*/*/skill.yaml')):
        doc = yaml.safe_load(path.read_text(encoding='utf-8'))
        env, skill, version, _ = path.relative_to(ROOT / 'skills').parts
        assert (env, skill, version) == (doc['environment'], doc['id'], str(doc['version'])), path
        versions[env, skill].append((path, doc))
    source_skill = defaultdict(set)
    counts = {env: dict.fromkeys((f'L{i}' for i in range(5)), 0) for env in ('sim', 'real', 'shared')}
    source_records = data(ROOT / 'docs/inventory/full-source-archive.json')['records']
    by_digest = defaultdict(list)
    for row in source_records:
        by_digest[row['public_sha256']].append(row['original_sha256'])
    skills = []
    for (env, sid), group in sorted(versions.items()):
        old = previous.get((env, sid), {})
        path, doc = next(((p,d) for p,d in group if p.parent.name == old.get('recommended_version')), group[-1])
        if sid in released_ids:
            preferred=next(((p,d) for p,d in group if p.parent.name=='0.2.0'),None)
            if preferred is not None:path,doc=preferred
        for package, m in group:
            version_key = f'{env}/{sid}@{package.parent.name}'
            origin = m.get('source') or {}
            if isinstance(origin, dict) and origin.get('archive_path'):
                source_skill[origin['archive_path']].add(version_key)
                source_skill[origin['archive_path'].removeprefix('archive/source/')].add(version_key)
                if origin.get('public_sha256'):
                    for source_record in source_records:
                        if source_record.get('public_sha256') == origin['public_sha256']:
                            source_skill[source_record['root'] + '/' + source_record['path']].add(version_key)
            for py in package.parent.rglob('*.py'):
                digest = hashlib.sha256(py.read_bytes().replace(b'\r\n',b'\n')).hexdigest()
                for original in by_digest[digest]:
                    source_skill[original].add(version_key)
                for source_record in source_records:
                    if source_record.get('public_sha256') == digest:
                        source_skill[source_record['root'] + '/' + source_record['path']].add(version_key)
        version = path.parent.name
        if sid in released_ids and any(p.parent.name == '0.2.0' for p, _ in group):
            path, doc = next((p,d) for p,d in group if p.parent.name == '0.2.0')
            version = '0.2.0'
        counts[env][doc['level']] += 1
        entry = doc.get('entrypoint')
        code = path.with_name(entry.split(':')[0]) if entry else path.with_name('skill.py')
        record = dict(id=sid, environment=env, level=doc['level'], recommended_version=version,
                      status=doc['status'], runtime_verified=bool(doc.get('runtime_verified', False)),
                      manifest_license=doc.get('license', doc.get('license_note', 'inherited or unknown; verify source-specific terms')), source_origin=doc.get('source', {}).get('origin', 'see source manifest'),

                      description=doc.get('description', sid), description_zh=doc.get('description_zh', doc.get('description_en', doc.get('description', sid))),
                      entrypoint=entry, manifest='../'+path.relative_to(ROOT).as_posix(),
                      route=doc.get('route','existing'), dependencies=doc.get('dependencies', []), skill_dependencies=doc.get('skill_dependencies', []), source=doc.get('source', {}), inputs=doc.get('inputs', []), preconditions=doc.get('preconditions', []), postconditions=doc.get('postconditions', []), limitations=doc.get('limitations', []),
                      verification=doc.get('verification','existing-record'), platforms=doc.get('platforms',[]),
                      spec_zh='../'+path.with_name('SKILL.md').relative_to(ROOT).as_posix() if path.with_name('SKILL.md').is_file() else None,
                      spec_en='../'+path.with_name('SKILL.en.md').relative_to(ROOT).as_posix() if path.with_name('SKILL.en.md').is_file() else None,
                      versions=[p.parent.name for p,d in group],
                      hosts=[dict(platform=platform, level=doc['level'], entrypoint=entry, dependencies=doc.get('dependencies', []), skill_dependencies=doc.get('skill_dependencies', []), preconditions=doc.get('preconditions', []), postconditions=doc.get('postconditions', []), limitations=doc.get('limitations', []), evidence=doc.get('evidence', [])) for platform in doc.get('platforms', [])])
        for name, candidate in [('code',code),('spec_zh',path.with_name('SKILL.md')),('spec_en',path.with_name('SKILL.en.md')),('demo',path.with_name('example.py')),('evidence',path.parent/'evidence/validation.json')]:
            if candidate.is_file(): record[name]='../'+candidate.relative_to(ROOT).as_posix()
        skills.append(record)
    targets = []
    summary = Counter()
    digest_refs = defaultdict(set)
    for row in source_records:
        digest_refs[row['original_sha256']].update(source_skill[row['root'] + '/' + row['path']])
        digest_refs[row['original_sha256']].update(source_skill[row['public_path']])
        digest_refs[row['original_sha256']].update(source_skill[row['original_sha256']])
    for row in source_records:
        p = ROOT / row['public_path']
        content = p.read_bytes()
        assert hashlib.sha256(content).hexdigest() == row['public_sha256'], p
        row['asset_id'] = 'src-' + row['original_sha256'][:16]
        row['environment'] = 'sim' if 'sim' in row['root'] else 'real'
        row['related_skills'] = sorted(digest_refs[row['original_sha256']])
        row['related_skill_ids'] = sorted({skill.split('@')[0].split('/', 1)[1] for skill in row['related_skills']})
        row['usage'] = 'see-skill' if row['related_skills'] else 'archive-only'
        row['original_source_records'] = [dict(root=x['root'], path=x['path'], original_sha256=x['original_sha256']) for x in source_records if x.get('public_path') == row['public_path']]
        row['verification'] = 'source-indexed'
        row['license'] = 'upstream terms require confirmation'
        row['summary'] = p.stem
        row['sha256'] = row['public_sha256']
        row['original_version'] = Path(row['path']).stem
        row['entrypoint'] = 'see Skill manifest' if row['related_skills'] else 'source-only; not independently callable'
        row['adaptation'] = 'inspect imports, platform, and task preconditions'
        row['dependency_sources'] = []
        if p.suffix == '.py':
            try:
                tree = ast.parse(content)
            except SyntaxError:
                row['verification'] = 'historical-syntax-error'
            else:
                row['verification'] = 'syntax-checked'
                doc = ast.get_docstring(tree)
                row['summary'] = (doc.splitlines()[0] if doc else p.stem)[:180]
                row['imports'] = sorted({n.module or ('.'*n.level) for n in ast.walk(tree) if isinstance(n, ast.ImportFrom)} | {a.name for n in ast.walk(tree) if isinstance(n, ast.Import) for a in n.names})
                row['dependency_sources'] = row['imports']
        row['original_source_records'] = [dict(root=x['root'], path=x['path'], original_sha256=x['original_sha256']) for x in source_records if x.get('public_path') == row['public_path']]
        summary[row['publication']] += 1
    totals = dict(raw_files=len(source_records), unique_assets=len(digest_refs), duplicate_file_count=len(source_records)-len(digest_refs),
                  source_snapshot=sum(row['publication'] != 'local-original' for row in source_records), redacted_for_publication=sum(row['publication'] == 'parameterize-site-config' for row in source_records), local_only=sum(row['publication'] == 'local-original' for row in source_records), source_formats=dict(Counter(Path(row['public_path']).suffix.lower() or '[no extension]' for row in source_records)), direct_source_links=sum(bool(v) for v in digest_refs.values()), publication=dict(summary))
    emit(LIBRARY/'source-assets.json',dict(schema=3,**totals,source_files=source_records))
    emit(ROOT/'docs/inventory/full-source-archive.json',dict(schema=3, purpose='Full public source inventory. A file is not automatically a Skill.',raw_python_files=totals['raw_files'],unique_source_digests=totals['unique_assets'],duplicate_file_count=totals['duplicate_file_count'],records=source_records))
    for en in (False,True):
        other = 'source-assets.md' if en else 'source-assets.en.md'
        lines = ['# Source asset library' if en else '# 源码与实验资产目录','',link(other,'中文' if en else 'English'),
                 (f"{totals['raw_files']} source records, {totals['unique_assets']} unique original digests. See the JSON for imports, public and original hashes, and usage status." if en else f"收录 {totals['raw_files']} 份来源记录，按原件摘要去重后为 {totals['unique_assets']} 个实现。JSON 包含依赖导入、原件与公开版摘要及调用条件。"),'',link('source-assets.json','Machine-readable index' if en else '机器可读索引'),
                 '| Asset | Source | Publication | Related Skill versions |' if en else '| 资产 | 源码 | 公开状态 | 关联 Skill 版本 |','| --- | --- | --- | --- |']
        for r in source_records:
            refs = []
            for ref in r['related_skills']:
                k, ver = ref.split('@'); refs.append(link('../skills/'+k+'/'+ver+'/skill.yaml',ref))
            lines.append(f"| {r['asset_id']} | {link('../'+r['public_path'],r['root']+'/'+r['path'])} | {r['publication']} | {' · '.join(refs)} |")
        save(LIBRARY/('source-assets.en.md' if en else 'source-assets.md'),'\n'.join(lines))
        lines = ['# Skill Library' if en else '# Skill 能力目录','',link('skills.md' if en else 'skills.en.md','中文' if en else 'English'),
                 '| Skill | Environment | Level | Recommended | Status | Scope | Spec | Code |' if en else '| Skill | 环境 | 层级 | 推荐版本 | 状态 | 作用 | 说明 | 源码 |','| --- | --- | --- | --- | --- | --- | --- | --- |']
        for row in skills:
            spec = row.get('spec_en' if en else 'spec_zh',row['manifest'])
            lines.append(f"| {row['id']} | {row['environment']} | {row['level']} | {row['recommended_version']} | {row['status']} | {cell(row['description' if en else 'description_zh'])} | {link(spec,'Spec' if en else '说明')} | {link(row.get('code',row['manifest']),'Code' if en else '源码')} |")
        save(LIBRARY/('skills.en.md' if en else 'skills.md'),'\n'.join(lines))
    catalog.update(schema_version=3,skills=skills+targets,skill_counts=counts,
                   full_source_archive=dict(**totals,index='source-assets.json'))
    emit(LIBRARY/'catalog.json',catalog)

    site_skills = []
    for skill in skills:
        base = skill['manifest'].removeprefix('../')
        site_skills.append(dict(id=skill['id'], environment=skill['environment'], level=skill['level'], version=skill['recommended_version'], status=skill['status'], runtime_verified=skill['runtime_verified'], nameZh=skill['description_zh'], nameEn=skill['description'], descZh=skill['description_zh'], descEn=skill['description'], spec='https://github.com/efc-robot/CapSule/blob/main/' + base.replace('/skill.yaml','/SKILL.md'), specEn='https://github.com/efc-robot/CapSule/blob/main/' + base.replace('/skill.yaml','/SKILL.en.md'), manifest='https://github.com/efc-robot/CapSule/blob/main/' + base, code='https://github.com/efc-robot/CapSule/blob/main/' + base.replace('/skill.yaml','/skill.py'), evidence='https://github.com/efc-robot/CapSule/blob/main/' + base.replace('/skill.yaml','/evidence/validation.json'), archive='https://github.com/efc-robot/CapSule/blob/main/' + skill.get('source',{}).get('archive_path','library/source-assets.md')) )
    emit(ROOT/'docs/site/capability-index.json',dict(schema_version=1,skills=site_skills,counts=counts,source=totals))

    target_path = ROOT / 'docs/inventory/unavailable-level-targets.json'
    target_specs = ROOT / '.git/skill_level_specs.txt'
    targets = []
    if target_specs.is_file():
        for line in target_specs.read_text(encoding='utf-8').splitlines():
            if not line or line.startswith('#'):
                continue
            env, level, sid, source, symbol, zh, en = line.split('|')
            targets.append(dict(id=sid, environment=env, level=level, archive_source=source,
                                symbol=symbol, description_zh=zh, description=en,
                                status='design-target-not-registered',
                                reason='The indexed source is present, but its high-level orchestration boundary and runtime adapter are not independently callable from this package.'))
    save(target_path, json.dumps({'count':len(targets), 'skills_counted':0, 'level_targets':targets}, ensure_ascii=False, indent=2))
    print(json.dumps({'skills':len(skills),'levels':counts,'source':totals},ensure_ascii=False))

if __name__ == '__main__':
    main()
