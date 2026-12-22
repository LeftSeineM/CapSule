"""Build a navigable, heuristic category index for unlinked source assets."""
from collections import defaultdict
from pathlib import Path
import json
import re

ROOT = Path(__file__).resolve().parents[1]
INDEX = ROOT / 'library' / 'source-assets.json'
OUTPUT = ROOT / 'library' / 'infrastructure-assets.json'

CATEGORIES = {
    'control': ('控制与执行', 'Control and execution'),
    'motion': ('运动与轨迹', 'Motion and trajectories'),
    'grasp': ('抓取与夹持', 'Grasping and grasp state'),
    'perception': ('视觉与感知', 'Vision and perception'),
    'calibration': ('标定与坐标', 'Calibration and coordinate frames'),
    'runtime': ('机器人连接与 SDK', 'Robot connection and SDK'),
    'simulation': ('仿真环境与场景', 'Simulation and scenes'),
    'task': ('任务流程与编排', 'Task flows and orchestration'),
    'replay': ('回放、数据与评估', 'Replay, data and evaluation'),
    'utility': ('工具、测试与辅助', 'Utilities, tests and support'),
    'review': ('待人工归类', 'Needs manual classification'),
}

TOKENS = {
    'control': r'control|controller|command|execute|action|servo|运动|控制|执行|动作|伺服',
    'motion': r'motion|trajectory|path|route|ik\b|kinematic|move|approach|withdraw|轨迹|路径|运动学|移动|接近|撤离',
    'grasp': r'grasp|gripper|finger|pick|hold|release|夹爪|抓取|夹持|取物|释放|持物',
    'perception': r'vision|visual|image|camera|depth|point.?cloud|detect|segment|observe|感知|视觉|图像|相机|深度|观测|检测',
    'calibration': r'calibrat|transform|coordinate|frame|extrinsic|intrinsic|标定|坐标|变换|外参|内参',
    'runtime': r'\bsdk\b|session|connect|rpc|client|service|device|vendor|设备|会话|连接|通信|厂商',
    'simulation': r'isaac|robodojo|simulat|physx|mujoco|scene|asset|usd\b|仿真|场景|模型|资产',
    'task': r'task|episode|workflow|pipeline|tower|mahjong|pour|toast|pen|drawer|任务|流程|搭塔|麻将|倾倒|吐司|笔筒|抽屉',
    'replay': r'replay|record|trajectory.?data|dataset|evidence|metric|evaluate|audit|video|回放|记录|数据集|证据|指标|评估|审计|录像',
    'utility': r'test|debug|diagnos|helper|util|batch|config|manifest|tool|测试|调试|诊断|辅助|批处理|配置|工具',
}
PATTERNS = {key: re.compile(value, re.IGNORECASE) for key, value in TOKENS.items()}


def main():
    source = json.loads(INDEX.read_text(encoding='utf-8'))['source_files']
    linked = {row['original_sha256'] for row in source if row.get('related_skills')}
    unique = {}
    for row in source:
        if row['original_sha256'] not in linked:
            unique.setdefault(row['original_sha256'], []).append(row)

    records = []
    for digest, copies in sorted(unique.items()):
        primary = copies[0]
        text = ' '.join((primary.get('path', ''), primary.get('summary', '')))
        matches = [key for key, pattern in PATTERNS.items() if pattern.search(text)]
        root = primary.get('root', '')
        if 'sim' in root:
            matches.append('simulation')
        if 'calibration' in root:
            matches.append('calibration')
        if root in ('65-real', '85-real-scan', '85-real-pen', '85-real-pour', 'legacy-tower-real'):
            matches.append('runtime')
        categories = sorted(set(matches)) or ['review']
        confidence = 'heuristic' if len(categories) < 4 and categories != ['review'] else 'broad-review'
        records.append({
            'asset_id': primary['asset_id'], 'original_sha256': digest,
            'category_ids': categories,
            'classification': 'filename-summary-import-and-source-root heuristic',
            'review_status': 'unreviewed', 'confidence': confidence,
            'environment': primary.get('environment'),
            'paths': [{
                'root': row['root'], 'source_path': row['path'], 'public_path': row['public_path'],
                'public_sha256': row['public_sha256'], 'publication': row.get('publication'),
                'imports': row.get('imports', []), 'summary': row.get('summary', ''),
                'verification': row.get('verification'), 'entrypoint': row.get('entrypoint'),
                'adaptation': row.get('adaptation'),
            } for row in copies],
        })

    grouped = defaultdict(list)
    for record in records:
        for category in record['category_ids']:
            grouped[category].append(record)
    document = {
        'schema': 1,
        'purpose': 'Heuristic navigation index for unique source digests with no direct Skill association. Categories may overlap and do not assert callability or runtime validation.',
        'unlinked_unique_source_digests': len(records),
        'classification_reviewed': 0,
        'taxonomy': [{'id': key, 'name_zh': value[0], 'name_en': value[1], 'unique_assets': len(grouped[key])}
                     for key, value in CATEGORIES.items()],
        'assets': records,
    }
    OUTPUT.write_text(json.dumps(document, ensure_ascii=False, indent=2) + chr(10), encoding='utf-8')

    for english in (False, True):
        lines = ['# Unlinked Infrastructure Source Index' if english else '# 未关联 Skill 的基础设施源码分类', '',
                 ('Heuristic multi-label triage for source navigation. Categories may overlap. The classification is unreviewed and does not certify that an asset is callable, safe to run, or validated.' if english else
                  '本页按文件名、源码摘要和来源目录进行启发式多标签归类，供检索源码使用。分类尚未逐项人工审核，不代表可直接调用、可安全运行或已经验证。一个源码资产可出现在多个用途类别中，因此分类数量不能相加成资产总数。'), '',
                 ('The index covers' if english else '本索引覆盖') + f" {len(records)} " + ('unique source digests with no direct Skill association.' if english else '个没有直接关联 Skill 的不同源码摘要。'), '',
                 '[Machine-readable index](infrastructure-assets.json)', '',
                 '| Category | Unique assets, may overlap |' if english else '| 分类 | 不同源码数（可重叠） |', '| --- | ---: |']
        for key, names in CATEGORIES.items():
            title = names[1] if english else names[0]
            lines.append(f'| [{title}](#category-{key}) | {len(grouped[key])} |')
        for key, names in CATEGORIES.items():
            title = names[1] if english else names[0]
            lines.extend(['', f'<a id="category-{key}"></a>', f'## {title}', '',
                          '| Asset | Source file | Summary | Verification / entry |' if english else '| 资产 | 源文件 | 索引摘要 | 校验状态 / 入口 |',
                          '| --- | --- | --- | --- |'])
            for item in grouped[key]:
                for path in item['paths']:
                    link = '../' + path['public_path']
                    summary = path['summary'].replace('|', '&#124;').replace(chr(10), ' ')
                    entry = f"{path.get('verification', 'unknown')} · {path.get('entrypoint', 'source only')}"
                    lines.append(f"| {item['asset_id']} | [{path['root']}/{path['source_path']}]({link}) | {summary} | {entry} |")
        filename = 'infrastructure-assets.en.md' if english else 'infrastructure-assets.md'
        (ROOT / 'library' / filename).write_text(chr(10).join(lines).rstrip() + chr(10), encoding='utf-8')
    print(json.dumps({'unlinked_unique_source_digests': len(records),
                      'category_counts': {key: len(grouped[key]) for key in CATEGORIES}}, ensure_ascii=False))


if __name__ == '__main__':
    main()
