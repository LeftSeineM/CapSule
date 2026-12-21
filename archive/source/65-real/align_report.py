"""Create a local comparison of original SDK views and calibrated analysis windows."""
import base64
import json
from pathlib import Path

import cv2
import numpy as np
from align_replay import ROOT, OLD, VIDEO, MOVIE
from tower_perception import Wrist
from robot import DIMS


def url(data):
    return "data:image/jpeg;base64," + base64.b64encode(data).decode()


def panel_data(report):
    panels = []
    labels = ["左底柱","右底柱","长板 · 调整前","长板 · 调整后","左上柱 · 调整前",
              "左上柱 · 调整后","右上柱 · 调整前","右上柱 · 调整后","短板","顶块","屋顶"]
    for label,(group,name,kind,sides) in zip(labels,VIDEO,strict=True):
        log = (OLD/(group+"_stages.jsonl")).read_bytes()
        pose = next(r["joints"] for r in map(json.loads,log.splitlines())
                    if r["event"]=="capture" and r["name"]==name)
        stage = group+"_"+name
        frames = [r for r in report["video"] if r["stage"]==stage]
        for side in sides:
            path = OLD/(("" if group=="tower" else group+"_")+name+"_"+side+".jpg")
            if not path.exists():
                continue
            raw = path.read_bytes()
            eye = Wrist((cv2.imdecode(np.frombuffer(raw,np.uint8),1),pose),side)
            z = .753+DIMS[kind][2]
            def projected(x,y):
                rect = np.array([[-x,-y],[x,-y],[x,y],[-x,y]])
                perimeter = np.vstack([np.linspace(a,b,32,endpoint=False)
                                       for a,b in zip(rect,np.roll(rect,-1,axis=0))])
                world = eye.tcp[:2]+perimeter[:,:1]*eye.right+perimeter[:,1:]*eye.down
                return eye.project(world,z).round(1).tolist()
            views = [url(cv2.imencode(".jpg",eye.view(z,wide=w))[1]) for w in (False,True)]
            cues = [r["inputs"][side].get("pixel_cue") for r in frames]
            offsets = [round(c["center_px"],1) for c in cues if c and "center_px" in c]
            panels.append(dict(label=label+" / "+("左腕" if side=="left" else "右腕"),
                               raw=url(raw),views=views,lines=[projected(.060,.080),projected(.120,.100)],
                               start=frames[0]["display_s"],offsets=offsets,
                               decisions=[r["decision"] for r in frames]))
    return panels


def main():
    report = json.loads((ROOT/"Align_离线验证.json").read_bytes())
    panels = panel_data(report)
    rows = []
    for key,label in [("post_serial","单腕抓柱 · 同步"),("post_async","单腕抓柱 · 后台"),
                      ("long_serial","双腕抓板 · 串行"),("long_async","双腕抓板 · 并行"),
                      ("post_place","上柱放置 · 已解码"),("bridge_place","板面放置 · 含深度解码")]:
        t = report["timing"][key]
        rows.append(f'<tr><td>{label}</td><td>{t["count"]}</td><td>{t["p50_ms"]:.1f}</td><td>{t["p95_ms"]:.1f}</td></tr>')
    html = """<!doctype html><html lang="zh"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Align · 真机对齐复核</title><style>
*{box-sizing:border-box}body{margin:0;background:#f5f6f8;color:#182638;font:16px/1.65 "Microsoft YaHei",sans-serif}
main{max-width:1250px;margin:auto;padding:28px 3vw 65px}h1,h2,p{margin:0 0 13px}h1{font-size:30px}h2{font-size:21px}
header,.row{display:flex;align-items:center;justify-content:space-between;gap:10px;flex-wrap:wrap}
small,footer{color:#566679}select,button{font:inherit;background:white;border:1px solid #cad2da;border-radius:7px;padding:6px 12px;color:inherit}
button{cursor:pointer}section{padding:20px;background:white;border:1px solid #e0e4e9;border-radius:14px;margin:18px 0}
.grid{display:grid;grid-template-columns:1.3fr 1fr;gap:18px;align-items:center}
img,canvas,video{display:block;width:100%;border-radius:6px}figure{margin:0;text-align:center}figcaption{color:#53657a;font-size:14px;padding-top:6px}
b{color:#a4470c}strong{color:#076654}.num{font-size:21px;font-weight:700}a{color:#176096}
table{width:100%;border-collapse:collapse;margin:10px 0}td,th{text-align:right;border-bottom:1px solid #e6ebef;padding:6px}td:first-child,th:first-child{text-align:left}
#projected{max-height:420px;object-fit:contain}#info{font-size:15px;margin-top:14px}
@media(max-width:760px){.grid{grid-template-columns:1fr}section{padding:12px}h1{font-size:24px}}
</style><main><header><h1>Align · 真机对齐复核</h1><small>65 号 EX001　/　历史回放　/　无动作下发</small></header>
<section><div class="row"><select id="choice" aria-label="选择物块和阶段"></select>
<div><button id="view">切到窄视野</button> <button id="overlay">隐藏范围</button></div></div>
<div class="grid" style="margin-top:15px"><figure><canvas width="640" height="480" id="photo"></canvas>
<figcaption>原始腕图 640 × 480　<b>橙色为局部范围</b>　<strong>青色为宽视野</strong></figcaption></figure>
<figure><img id="projected" alt="腕图按估计物体顶面反投影"><figcaption id="caption"></figcaption></figure></div>
<div id="info"></div><small>投影按桌面估计高度 0.753 m 加名义物高计算。边框表示取样范围，超出原图的区域无观测。原始腕图独立保存，录像对照使用同一停点稍后的画面。</small></section>
<section><div class="row"><h2>三视角原录像对照</h2><button id="jump">跳到所选停点</button></div>
<video controls preload="metadata" src="MOVIE_NAME"></video>
<small>原成片含变速及空档。11 个停点各取 4 帧，共 44 帧。仅评估停点内的视觉判断，关节来自对应的静止回执。两个停点提示修正，九个提示补观测。</small></section>
<section><h2>抓取时，能否看出偏差变小？</h2>
<p>相对夹爪中心的横向像素偏差绝对值。历史操作者完成了这些调整。像素值仅适合同一腕、同一物块的局部比较。</p>
<div class="row"><div>长板右腕<div class="num">34.0 → 14.8 px</div></div><div>左上柱<div class="num">41.2 → 37.8 px</div></div><div>右上柱<div class="num">65.7 → 35.2 px</div></div></div>
<p style="margin-top:16px">另取 16 个原始抓取时刻，8 个有修正逆解候选，7 个需补观测，1 个偏角过大需重规划。没有一例直接判为对齐完成。加宽复查未新增可用候选。</p></section>
<section><h2>放置时，能否及时拦住误放？</h2>
<div class="grid"><figure><img src="65_1216长板_松手_seated_head.jpg"><figcaption>松爪前 · 前后差约 35.6 mm</figcaption></figure><figure><img src="65_1216长板_松手_after_release_head.jpg"><figcaption>松爪后 · 水平可见宽度约 14.1 mm</figcaption></figure></div>
<p>12 月 16 日失败样本在松爪前提示重对齐。悬空阶段四种高度假设中，两种缺边，两种修正逆解失败。历史成功长板也被要求再对齐，短板需要补观测。不能据此推断实机纠偏成功率。</p></section>
<section><h2>本机 CPU 耗时 · 毫秒</h2><table><tr><th>环节</th><th>计时次数</th><th>中位</th><th>P95</th></tr>ROWS</table>
<small>10 个单腕、6 个双腕停点各重复 4 轮。每次计 JPEG 解码、视觉和判断。上柱 5 段各 3 轮，板面 7 帧各 5 轮。均不含 SDK 取图、IK、路径检查和运动。重复计时不增加独立样本。</small></section>
<footer><a href="Align_离线验证.json">查看原始测量和来源哈希</a></footer>
<script>
const data=PANELS,select=document.querySelector('#choice'),canvas=document.querySelector('#photo'),ctx=canvas.getContext('2d'),video=document.querySelector('video');
let wide=true,show=true;
data.forEach((item,i)=>select.add(new Option(item.label,i)));
select.value=String(data.findIndex(x=>x.label==='长板 · 调整前 / 右腕'));
function render(){
 const item=data[+select.value],img=new Image();
 img.onload=()=>{if(item!==data[+select.value])return;ctx.drawImage(img,0,0);
 if(show)item.lines.forEach((pts,i)=>{ctx.beginPath();pts.forEach(([x,y])=>ctx.lineTo(x,y));ctx.closePath();ctx.strokeStyle=i?'#00ddc6':'#ff8324';ctx.lineWidth=3;ctx.stroke()})};img.src=item.raw;
 document.querySelector('#projected').src=item.views[+wide];
 document.querySelector('#caption').textContent=wide?'宽视野 481 × 401　约 24 × 20 cm':'局部 241 × 321　约 12 × 16 cm';
 document.querySelector('#info').textContent='对应成片 '+item.start.toFixed(2)+' 秒　/　'+(item.offsets.length?'横向误差（像素） '+item.offsets.join('　'):'横向像素偏差缺测')+'　/　'+(item.decisions[0]==='align'?'建议修正':'需补观测');
 document.querySelector('#view').textContent=wide?'切到窄视野':'切到宽视野';document.querySelector('#overlay').textContent=show?'隐藏范围':'显示范围'
}
select.onchange=render;document.querySelector('#view').onclick=()=>{wide=!wide;render()};
document.querySelector('#overlay').onclick=()=>{show=!show;render()};
document.querySelector('#jump').onclick=()=>{video.currentTime=data[+select.value].start;video.pause()};render()
</script></main></html>"""
    out = html.replace("MOVIE_NAME",MOVIE.name).replace("ROWS","".join(rows))
    (ROOT/"Align_真机对齐复核.html").write_text(out.replace("PANELS",json.dumps(panels,ensure_ascii=False)),encoding="utf8")
    print(len(panels))


if __name__ == "__main__":
    main()
