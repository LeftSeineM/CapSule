"""Compare locally archived runs using their published sensor and timing logs."""
import json
from pathlib import Path
from html import escape

root=Path(__file__).resolve().parent
doc="""<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width">
<title>EX001 双臂搭塔 · 视觉闭环</title>
<style>
body{margin:2% auto;padding:0 3%;max-width:1650px;color:#152b42;background:#f3f6f9;font:16px/1.6 system-ui,'Microsoft YaHei',sans-serif}
h1,h2,p{margin:10px 0}h2{margin:22px 0 8px;font-size:20px}main{display:grid;grid-template-columns:repeat(auto-fit,minmax(min(100%,460px),1fr));gap:15px}
header,footer,aside{padding:12px 14px}article{background:white;border-radius:12px;overflow:hidden;border:1px solid #d5dfe9}
button{color:#274665;border:1px solid #bfcfdd;padding:6px 10px;background:white;border-radius:7px;cursor:pointer}
button:hover{background:#ebf4ff}nav{display:flex;gap:5px;flex-wrap:wrap;padding:0 14px 10px}
section>button{margin:0 8px 12px 0;background:#173b5b;color:white;font-size:14px}section>button:hover{background:#2e5779}
video{width:100%;aspect-ratio:1280/470;object-fit:contain;display:block;background:#101e2e}
footer{font-size:14px;border-top:1px solid #e1e6ee;color:#536981}a{color:#1663a2}
b{font-size:19px}small{color:#50667d;font-size:14px}header span{float:right;font-weight:bold}.yes{color:#078160}.no{color:#ab511c}
</style><h1>EX001 双臂搭塔 · 视觉闭环</h1>
<p>Isaac Sim　/　G 型夹爪　/　头部 RGB-D ＋ 双腕彩色画面 ＋ 编码器反馈</p>
<small>播放器按实际墙钟计时，保留等待，低帧率时保持最近的相机画面。橙色为模型决策，绿色为下发的动作序列。支柱放置顺序由规则或 Q4 决定。</small>"""
doc+="""<h2>顶层转向前后 · Q4 异步组归位头图</h2>
<main><article><header>原朝向 · 三角面朝侧方</header><img width="100%" src="269739_归位头图.png" alt="转向前"></article>
<article><header>横放 · 三角面朝前，顶块长边沿短板</header><img width="100%" src="270726_归位头图.png" alt="转向后"></article></main>"""
sets=[("Q4 异步 · 增加夹持、预判与松爪复核",["270946"]),
      ("顶层横放 · 从空手到归位",["270736","270737","270726"]),
      ("原朝向 · 同节点复验",["269737","269738","269739"]),
      ("同布局 · 联动搬运与屋顶修正后",["269723","269721","269722"]),
      ("首轮 · 定位短板滑移与屋顶可达性问题",["269706","269709","269710"]),
      ("单项测试与中间复查",["269697","269715"])]
for title,ids in sets:
    ids=[j for j in ids if (root/(j+".mp4")).exists()]
    if not ids:
        continue
    doc+=f'<section><h2>{title}</h2><button onclick="group(this,true)">同组从头播放</button><button onclick="group(this,false)">暂停</button><main>'
    for job in ids:
        r=json.loads((root/(job+".json")).read_bytes())
        success=r["status"]=="placements_verified"
        count=str(r["placements"])+"/8"
        color="yes" if success else "no"
        status="视觉复核通过" if success else "阶段结束"
        marks=["右柱","左柱","长板","上柱 1","上柱 2","短板","顶块","屋顶"]
        if r.get("orientation"):
            marks[6:]=["横放顶块","换向","横放屋顶"]
        for choice in r["decisions"]:
            if not choice["layer"] and choice["arm"]=="L":
                marks[0],marks[1]=marks[1],marks[0]
        jumps="".join(f'<button onclick="jump(this,{start})">{marks[i]}</button>' for i,(_,start,_) in
                      enumerate(cmd for cmd in r["commands"] if cmd[0]=="approach"))
        doc+=f"""<article><header><span class="{color}">{status}　{count}</span><b>{escape(r['mode'])}</b></header>
<video muted playsinline controls preload="metadata" poster="{job}_终帧.jpg" src="{job}.mp4"></video>
<aside>墙钟 <b>{r['wall']:.1f} s</b>　物理 {r['rtf']:.3f}×　决策等待 {r['decision_wait']:.2f} s</aside>
<nav>{jumps}</nav><footer>{job}　<a href="{job}.mp4">完整录像</a>　<a href="{job}.json">时间与判据</a>　<a href="{job}.tar">传感器记录</a></footer></article>"""
    doc+="</main></section>"
doc+="""<script>
function group(b,run){document.querySelectorAll("video").forEach(v=>v.pause());if(run)b.closest("section").querySelectorAll("video").forEach(v=>{v.currentTime=0;v.play()})}
function jump(b,t){let v=b.closest('article').querySelector('video');v.currentTime=t;v.play()}
</script></html>"""
(root/"三组录像对比.html").write_text(doc,encoding="utf8")
