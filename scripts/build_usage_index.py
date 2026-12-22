"""Index every Skill version and its declared and statically observed dependencies."""
import ast
import json
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]


def main():
    records = []
    for manifest in sorted((ROOT / 'skills').glob('*/*/*/skill.yaml')):
        doc = yaml.safe_load(manifest.read_text(encoding='utf-8'))
        imports = set()
        parse_errors = []
        source_files = set(manifest.parent.rglob('*.py'))
        archive_path = (doc.get('source') or {}).get('archive_path')
        if archive_path and (ROOT / archive_path).suffix == '.py' and (ROOT / archive_path).is_file():
            source_files.add(ROOT / archive_path)
        for source in sorted(source_files):
            try:
                tree = ast.parse(source.read_bytes())
            except SyntaxError:
                parse_errors.append(source.relative_to(ROOT).as_posix())
                continue
            for node in ast.walk(tree):
                if isinstance(node, ast.Import):
                    imports.update(alias.name for alias in node.names)
                elif isinstance(node, ast.ImportFrom):
                    imports.add('.' * node.level + (node.module or ''))
        records.append({
            'id': doc['id'], 'environment': doc['environment'],
            'version': str(doc['version']), 'status': doc['status'],
            'package': manifest.parent.relative_to(ROOT).as_posix(),
            'manifest': manifest.relative_to(ROOT).as_posix(),
            'entrypoint': doc.get('entrypoint'),
            'declared_dependencies': doc.get('dependencies', []),
            'skill_dependencies': doc.get('skill_dependencies', []),
            'observed_imports': sorted(imports),
            'inspected_source_files': [source.relative_to(ROOT).as_posix() for source in sorted(source_files)],
            'syntax_incomplete_sources': parse_errors,
            'preconditions': doc.get('preconditions', []),
            'limitations': doc.get('limitations', []),
            'evidence': doc.get('evidence', []),
            'dependency_resolution': 'Read declarations, guide, and source context. Static imports may include standard-library, optional, local, or external modules. Runtime installation and availability are not checked.',
        })
    library = ROOT / 'library'
    document = {
        'schema': 1, 'version_packages': len(records),
        'skill_ids': len({(row['environment'], row['id']) for row in records}),
        'method': 'Manifest reading and AST inspection only. Sources are never imported or executed.',
        'versions': records,
    }
    (library / 'usage-index.json').write_text(json.dumps(document, ensure_ascii=False, indent=2) + chr(10), encoding='utf-8')
    for english in (False, True):
        lines = [
            '# All Skill versions and dependency clues' if english else '# 全部 Skill 版本与依赖线索', '',
            '[中文](skill-versions.md)' if english else '[English](skill-versions.en.md)', '',
            'Read the [usage and dependency guide](USAGE.en.md) first. This table covers every registered version, including historical versions. Declared dependencies and static imports are clues for setup. An empty declaration leaves dependency resolution to the guide and sources. Runtime availability remains untested unless evidence says otherwise.' if english else
            '请先阅读 [使用与依赖指南](USAGE.md)。本表覆盖全部已登记版本，包括历史版本。声明依赖和静态导入项用于环境排查，声明为空时继续检查说明与源码。环境可用性以相应验证证据为准。', '',
            '[JSON](usage-index.json)', '',
            '| Skill / version | Status | Entry | Declared dependencies | Observed imports | Files |' if english else
            '| Skill / 版本 | 状态 | 入口 | 声明依赖 | 静态导入线索 | 文件 |',
            '| --- | --- | --- | --- | --- | --- |',
        ]
        for row in records:
            base = '../' + row['package']
            guide = 'SKILL.en.md' if english else 'SKILL.md'
            deps = json.dumps(row['declared_dependencies'], ensure_ascii=False) if row['declared_dependencies'] else ('See guide and source' if english else '查看说明与源码')
            refs = f'[清单]({base}/skill.yaml) · [代码]({base}/skill.py) · [说明]({base}/{guide}) · [版本目录]({base})' if not english else f'[Manifest]({base}/skill.yaml) · [Code]({base}/skill.py) · [Guide]({base}/{guide}) · [Package]({base})'
            for evidence in row['evidence']:
                label = 'Evidence' if english else '证据'
                refs += f' · [{label}]({base}/{evidence})'
            values = [f"{row['environment']}/{row['id']}@{row['version']}", row['status'], row['entrypoint'] or 'See guide', deps, ', '.join(row['observed_imports']) or 'See source', refs]
            lines.append('| ' + ' | '.join(str(value).replace('|', '&#124;').replace(chr(10), ' ') for value in values) + ' |')
        name = 'skill-versions.en.md' if english else 'skill-versions.md'
        (library / name).write_text(chr(10).join(lines) + chr(10), encoding='utf-8')
    print(json.dumps({'version_packages': len(records), 'skill_ids': document['skill_ids']}, ensure_ascii=False))


if __name__ == '__main__':
    main()
