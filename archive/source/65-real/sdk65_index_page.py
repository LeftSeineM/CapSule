"""Local, static, searchable copy of the verified control inventory. No robot connection."""
import csv,json,html
from pathlib import Path
from collections import Counter
p=Path(__file__).resolve().parent
rows=list(csv.reader((p/'65_Sol接口清单.csv').open(encoding='utf-8-sig')))[1:]
data=json.loads((p/'65_control_live_catalog.json').read_bytes())
assert len(rows)==len(data['methods'])==len(set(x[1] for x in rows))
counts=Counter(x[3] for x in rows)
def escape(x):return html.escape(str(x))
def kinds(row):
    name=data['methods'][row[1]]['route']
    if name=='read':return '读取'
    if name.startswith('reviewed_'):return '动作与逆解'
    return '其他'
parts=[]
for row in rows:
    svc,key,route,result,ms,signature,note=map(escape,row)
    kind=kinds(row)
    state='pass' if result=='有回执' else 'neutral' if result=='未实测' else 'bad'
    parts.append(f'<tr data-type="{kind}" data-state="{result}"><td><strong>{key}</strong><details><summary>签名</summary><code>{signature}</code></details></td><td>{note}<br><code>{route}</code></td><td class="{state}">{result}</td><td>{ms or "—"}</td></tr>')
def options(seq):return ''.join('<option>'+escape(k)+'</option>' for k in seq)
docs='''<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>65 号 | Sol 接口实测</title><style>
body{margin:0;background:#f6f7f9;color:#172438;font:15px/1.65 "Microsoft YaHei",sans-serif}main{max-width:1200px;margin:auto;padding:34px 4%}
header{border-left:5px solid #e47921;padding-left:20px}h1{font-size:29px;margin:4px 0}p{color:#475970;margin:6px 0}
b{font-size:23px;padding-right:6px}section{display:flex;flex-wrap:wrap;gap:22px;margin:25px 0}
nav{display:flex;gap:10px;flex-wrap:wrap;align-items:center;padding:14px 0}input,select{padding:10px 14px;font:inherit;border:1px solid #c5cdd9;border-radius:7px;background:white}input{flex:1;min-width:180px}
article{overflow:auto;border-radius:10px;border:1px solid #dee3e9}table{border-collapse:collapse;width:100%;background:white;min-width:790px;text-align:left}
th{background:#eaeef4;color:#414f67}td,th{padding:12px;border-bottom:1px solid #edf0f4;vertical-align:top}td:nth-child(1){width:40%}td:nth-child(2){width:36%}td:last-child{text-align:right;font-variant-numeric:tabular-nums}td{overflow-wrap:anywhere}
summary{cursor:pointer;font-size:12px;color:#6a7889}code,strong{font:13px/1.5 Consolas,monospace;color:#506279}strong{font-size:15px;color:#142d4e;font-weight:bold}
.pass{color:#047256}.bad{color:#b13d19}.neutral{color:#637085}small{color:#6e7785}tr:hover{background:#fff9f3}
</style><main><header><small>EX001 · SDK 1.0.9 · 固定工位 · 2026-12-13</small><h1>65 号从臂 B 的 Sol 接口</h1>
<p>实机记录快照。页面仅供查阅，不连接机器人。展开签名可查看厂商方法的输入和返回类型。</p></header>
<section>'''+f'<span><b>{len(rows)}</b>厂商方法</span><span><b>25</b>组件</span>'+''.join(f'<span><b>{v}</b>{escape(k)}</span>' for k,v in sorted(counts.items()))+'''</section>
<p>有回执表示本轮读到了响应。流式接口仅抽一帧或一批。动作经过离线替身测试，真机未使能。耗时包含包装客户端调用开销。</p>
<nav><input id="q" placeholder="搜索 left_arm、深度、升降、力反馈、get_pose…" aria-label="搜索接口"><select id="kind" aria-label="类别"><option value="">全部类别</option>'''+options(['读取','动作与逆解','其他'])+'''</select><select id="state" aria-label="验证"><option value="">全部结果</option>'''+options(sorted(counts))+'''</select><span id="cnt"></span></nav>
<article><table><thead><tr><th>接口</th><th>Sol 调用路径</th><th>本版实机验证</th><th>耗时 (ms)</th></tr></thead><tbody>'''+''.join(parts)+'''</tbody></table></article>
<script>
const $=id=>document.getElementById(id);
function update(){let n=0;
let s=$('q').value.trim().toLowerCase();s=({'升降':'lift','夹爪':'gripper','双臂':'arm','头部':'head','腕':'arm_camera','深度':'depth','力反馈':'wrench','相机':'camera','归位':'homing','左臂':'left_arm','右臂':'right_arm'})[s]||s;
for(const tr of document.querySelectorAll('tbody tr')){
tr.hidden=(!tr.textContent.toLowerCase().includes(s)||($('state').value&&tr.dataset.state!=$('state').value)||($('kind').value&&tr.dataset.type!=$('kind').value));if(!tr.hidden)n++}
$('cnt').textContent=n+' 项'}
for(const e of document.querySelectorAll('input,select')) e.oninput=update;update();
</script></main></html>'''
(p/'65_Sol接口清单.html').write_text(docs,encoding='utf8')
