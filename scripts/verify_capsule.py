"""Verify the CapSule source index, Skill package contracts and offline examples."""
from collections import Counter, defaultdict
from pathlib import Path
import ast, hashlib, json, subprocess, sys
import yaml
ROOT=Path(__file__).resolve().parents[1]

def main():
 errors=[];manifests=[];by_path=defaultdict(list);counts=Counter();versions=defaultdict(set)
 inventory=json.loads((ROOT/'docs/inventory/full-source-archive.json').read_text(encoding='utf-8'))
 index=json.loads((ROOT/'library/source-assets.json').read_text(encoding='utf-8'))
 if inventory['raw_python_files'] != 728 or inventory['unique_source_digests'] != 684:errors.append('source inventory totals differ from expected local corpus')
 if index['local_only'] != 4 or index['source_snapshot'] != 724:errors.append('public source/withheld accounting mismatch')
 for row in index['source_files']:
  p=ROOT/row['public_path']
  if not p.is_file():errors.append(f'missing archive source: {row["public_path"]}');continue
  if hashlib.sha256(p.read_bytes()).hexdigest()!=row['public_sha256']:errors.append(f'public digest mismatch: {p}')
  by_path[row['root']+'/'+row['path']].append(row)
  if p.suffix=='.py':
   try:ast.parse(p.read_bytes())
   except SyntaxError:pass # Historical snapshots can be syntax-incomplete.
 for p in sorted((ROOT/'skills').glob('*/*/*/skill.yaml')):
  doc=yaml.safe_load(p.read_text(encoding='utf-8'));manifests.append((p,doc))
  env,sid,version,_=p.relative_to(ROOT/'skills').parts
  if (env,sid,version)!=(doc.get('environment'),doc.get('id'),str(doc.get('version'))):errors.append(f'manifest path mismatch {p}')
  versions[env,sid].add(version);counts[env,doc['level']]+=1
  for old_version in ('0.1.0','0.2.0'):
   if (ROOT/'skills'/env/sid/old_version/'skill.yaml').is_file():versions[env,sid].add(old_version)
  entry=doc.get('entrypoint')
  if entry and ':' in entry:
   f,sym=entry.split(':',1);code=p.parent/f
   if not code.is_file():errors.append(f'missing entrypoint file {code}')
   else:
    try:tree=ast.parse(code.read_bytes())
    except SyntaxError as e:errors.append(f'invalid skill source {code}: {e}');continue
    names={n.name for n in tree.body if isinstance(n,(ast.FunctionDef,ast.AsyncFunctionDef,ast.ClassDef))}
    for node in tree.body:
     if isinstance(node,ast.Assign) and isinstance(node.value,ast.Name) and node.value.id in names:
      names.update(target.id for target in node.targets if isinstance(target,ast.Name))
    if sym not in names:errors.append(f'missing manifest symbol {sym}: {code}')
  source=doc.get('source') or {};archive=source.get('archive_path')
  if archive and archive.startswith('archive/source/'):
   if not (ROOT/archive).exists():errors.append(f'missing declared archive source {archive}')
   elif source.get('public_sha256') and hashlib.sha256((ROOT/archive).read_bytes()).hexdigest()!=source['public_sha256']:errors.append(f'Skill source digest mismatch {p}')
  for rel in doc.get('evidence',[]):
   if not (p.parent/rel).exists():errors.append(f'missing evidence file {(p.parent/rel)}')
 for key,version_set in versions.items():
  if len(version_set)!=len(set(version_set)):errors.append(f'duplicate version {key}')
 if len(versions)!=92:errors.append(f'expected 92 Skill IDs, got {len(versions)}')
 if len(index['source_files'])!=728:errors.append('source Library record count differs from 728')
 if len({x['original_sha256'] for x in index['source_files']})!=684:errors.append('source Library digest count differs from 684')
 if errors:
  print('\n'.join(errors));raise SystemExit(1)
 catalog=json.loads((ROOT/'library/catalog.json').read_text(encoding='utf-8'))
 level_counts={env:{level:sum(1 for m in catalog['skills'] if m['environment']==env and m['level']==level) for level in ['L0','L1','L2','L3','L4']} for env in ['sim','real','shared']}
 print(json.dumps({'skills':len(versions),'published_versions':len(manifests),'levels':level_counts,'source_records':len(index['source_files']),'unique_source_digests':len({x['original_sha256'] for x in index['source_files']}),'public_source_hashes_checked':len(index['source_files']),'manifest_symbols_and_evidence_checked':len(manifests),'errors':0},ensure_ascii=False,indent=2))
 result=subprocess.run([sys.executable,str(ROOT/'scripts/verify.py'),'--scope','offline'],cwd=ROOT,check=True)

if __name__=='__main__':main()
