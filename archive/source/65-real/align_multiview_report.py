"""Standalone three-camera audit sheet, drawn on the original JPEGs in the browser."""
import base64
import json
import numpy as np

from align_multiview import head_pixels, footprint, fk_from_joints
from align_multiview_replay import ROOT, CASES, load_case
from robot import DIMS
from tower_perception import depth_geometry
from tower_support import decode_depth


def overlays(record, case):
    _,kind,sides,top,joints,frames,_ = case
    depth = decode_depth(frames["depth"])
    head = record["fusion"]["head"]
    camera = depth_geometry(depth)
    xyz = camera.origin + camera.rays * depth[...,None]
    center = np.mean([fk_from_joints(joints,s) for s in sides],0)
    if kind == "post":
        region = np.linalg.norm(xyz[:,:,:2]-center[:2]*1000,axis=2)<DIMS[kind][0]*1500
        head["search"] = footprint(center,[1.,0.],[.186,.186],top)
    else:
        region = (abs(xyz[:,:,0]-center[0]*1000)<110)&(abs(xyz[:,:,1]-center[1]*1000)<250)
    region &= (depth>0)&(abs(xyz[:,:,2]-head.get("plane_m",top)*1000)<9)
    pts = xyz[region]
    head["cloud"] = head_pixels(pts[::max(1,len(pts)//800)]/1000).round(1).tolist() if len(pts) else []
    record["images"] = {k:"data:image/jpeg;base64,"+base64.b64encode(frames[k]).decode()
                        for k in ("head","left","right")}
    # Do not embed inverse-kinematics command arrays in a viewer.
    record.pop("candidate",None)
    return record


def main():
    report = json.loads((ROOT/"Align_多视角回放.json").read_bytes())
    cases = []
    for item in CASES:
        case = load_case(item)
        record = report["records"][case[0]]
        if record["initial"]["action"]=="observe":
            cases.append(overlays(record,case))
    data = json.dumps(dict(cases=cases,timing=report["timing"]),ensure_ascii=False)
    (ROOT/"Align_七例三视角.html").write_text(PAGE.replace("PAGE_DATA",data),encoding="utf8")


PAGE = r"""<!doctype html>
<html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width,initial-scale=1">
<title>Align · 三视角复核</title>
<style>
*{box-sizing:border-box}body{margin:0;color:#192531;background:#f0f3f5;font:15px/1.6 "Microsoft YaHei UI",sans-serif}
main{max-width:1520px;margin:auto;padding:22px 3vw 66px}header,.row,nav,.legend{display:flex;gap:10px;align-items:center;flex-wrap:wrap}header,.row{justify-content:space-between}
h1,h2,p{margin:0}h1{font-size:27px}h2{font-size:18px}small,footer,.muted{color:#566575;font-size:13px}
b{color:#007569}nav{margin:18px 0 12px;gap:7px}button{font:inherit;border-radius:8px;background:white;border:1px solid #d1dbe0;padding:7px 13px;color:inherit;cursor:pointer}
nav button{flex:auto;text-align:left;line-height:1.45;font-weight:600}nav small{display:block;font-weight:400}button[aria-pressed=true]{background:#163448;color:white;border-color:#163448}
button[aria-pressed=true] small{color:#cde5ec}button:hover{border-color:#008d80}
section{background:white;border:1px solid #dae3e8;border-radius:14px;padding:16px 18px;margin:10px 0}
#reason{font-size:16px;margin-top:8px}#outcome{margin-top:6px;color:#525e68}
.grid{display:grid;grid-template-columns:1.02fr 1fr;gap:12px;margin-top:12px}.pair{display:grid;gap:10px;grid-template-columns:1fr 1fr;align-content:start}
figure{margin:0;min-width:0}canvas{width:100%;display:block;background:#162736;border-radius:8px;cursor:zoom-in}
figcaption{display:flex;justify-content:space-between;gap:5px;align-items:center;font-weight:600;margin:0 0 5px}
.detail{margin-top:7px;font-size:13px;font-variant-numeric:tabular-nums}.legend{margin:12px 0 4px;gap:14px;font-size:13px}
label{cursor:pointer}input{accent-color:#0b7d78;vertical-align:middle}i{display:inline-block;width:11px;height:11px;margin:0 5px;border-radius:2px}
table{width:100%;border-collapse:collapse;font-variant-numeric:tabular-nums;margin:9px 0}th,td{border-bottom:1px solid #e4ebee;padding:7px 8px;text-align:left}
th{font-size:13px;color:#576b78}tr[data-id]{cursor:pointer}tr.active,tr[data-id]:hover{background:#e7f5f3}.tag{display:inline-block;padding:3px 10px;border-radius:5px;font-size:13px;color:#0c705e;background:#e2f6f0}.wait{color:#945413;background:#fff1d9}
dialog{max-width:96vw;background:#122331;color:white;border:0;padding:12px;border-radius:12px}dialog::backdrop{background:#03101cc9}dialog canvas{width:auto;max-width:92vw;max-height:80vh;border-radius:0;cursor:zoom-out}dialog button{background:none;margin-bottom:8px}
a{color:#006d6c}#brief{font-size:16px}#brief strong{font-size:22px;margin:0 5px}
@media(max-width:920px){.grid{grid-template-columns:1fr}nav{display:grid;grid-template-columns:repeat(3,1fr)}main{padding:12px}.scroll{overflow:auto}table{min-width:690px}}
@media(max-width:550px){.pair{grid-template-columns:1fr}nav{grid-template-columns:1fr 1fr}section{padding:12px}}
</style>
<main><header><div><small>65 号 EX001　/　历史真机停点　/　离线复核</small><h1>Align · 三视角对齐</h1></div><div id="brief">新增修正候选 <strong>3 / 7</strong>　仍需补看 <strong>4</strong></div></header>
<nav id="tabs"></nav>
<section><div class="row"><h2 id="title"></h2><div><button id="prev">← 上一例</button> <button id="next">下一例 →</button> <button id="plain">查看原图</button></div></div>
<p id="reason"></p><p id="outcome"></p>
<div class="legend">
<label><input type="checkbox" checked id="zone"><i style="background:#ff922f"></i>搜索范围</label>
<label><input type="checkbox" checked id="object"><i style="background:#05b99e"></i>物块投影 / 腕部边线</label>
<label><input type="checkbox" checked id="depth"><i style="background:#468bfd"></i>高度带深度点</label>
<label><input type="checkbox" checked id="jaw"><i style="background:#a073e5"></i>夹指内缘</label>
<label><input type="checkbox" checked id="goal"><i style="background:#eb4567"></i>末端投影 → 估计目标</label>
<small>点图放大</small></div>
<div class="grid"><figure><figcaption>头部相机 <small>1280 × 720</small></figcaption><canvas id="head"></canvas><p class="detail" id="headinfo"></p></figure>
<div class="pair"><figure><figcaption>左腕 <small id="leftRole"></small></figcaption><canvas id="left"></canvas><p class="detail" id="leftinfo"></p></figure>
<figure><figcaption>右腕 <small id="rightRole"></small></figcaption><canvas id="right"></canvas><p class="detail" id="rightinfo"></p></figure></div></div>
<small>头图框按标定及名义尺寸投影。蓝点仅表示候选高度附近的深度，不等同于分割真值。腕图青线按可见木边拟合。副腕虚线圆表示目标可能出现的区域。红色连线表示视觉估计的偏差，不能直接下发。</small>
</section>
<section class="scroll"><h2>逐例比较</h2><table><thead><tr><th>停点</th><th>原判</th><th>融合结果</th><th>估计顶面 −3 mm / +3 mm</th><th>历史实际后续</th></tr></thead><tbody id="rows"></tbody></table>
<small>共 16 个独立抓前停点，原有 9 个有结论的停点保持原判。7 个开发样本按名义高度评估，另对输入高度作敏感性分析。历史后续仅在决策完成后加入对照。图像和回执按同一停点关联，缺少逐路硬件同步证明。</small></section>
<section class="scroll"><h2>本地耗时 · 毫秒</h2><table><thead><tr><th>同批次</th><th>原版中位</th><th>融合版中位</th><th>融合版 P95</th></tr></thead><tbody id="times"></tbody></table>
<small>相同原件、相同 CPU 和双线程池，交替执行，预热一轮后各四轮。含解码、视觉、判断和必要时的候选逆解。未计 SDK、路径校验和运动。重复计时不增加样本数。</small></section>
<footer><a href="Align_多视角回放.json">测量明细</a>　·　<a href="Align_真机对齐复核.html">上版宽窄视野与录像</a>　·　所有照片已嵌入，页面可离线打开。</footer>
</main><dialog id="zoom"><button>关闭 ×</button><canvas id="large"></canvas></dialog>
<script>
const {cases,timing}=PAGE_DATA;
const $=id=>document.getElementById(id), views=['head','left','right'];
const names=['左底柱','右底柱','前侧左底柱','长板重抓','长板夹点内移','长板新腕姿','长板精调'];
const why=['抓取点附近没有可用的柱顶深度，主腕的两条夹边也未通过尺寸复核。','右腕在三个投影高度都找到了两条木边，头部深度支持同一柱子。头腕沿长轴仍有 26.6 mm 分歧，需要复核。','头部能看到局部顶面。左腕边线跨度不稳定，右腕视野边缘只覆盖了部分搜索区域。','右腕补出了板边。头部预测的右端余量与腕图相差约 6 mm，两腕都能给出修正候选。','两个腕图只覆盖局部。头部补齐长轴和沿板位置，右端距离的两种估计相差约 7 mm。','头部和右腕对右端距离的估计相差约 23 mm，保留补观测。','深度连通区超出已知板长，附近还有其他木块。板端位置无法唯一确定。'];
const later=['随后试抬通过','随后试抬通过，修正可能多余','随后试抬通过','试抬时夹持变化','试抬通过，修正可能多余','合爪后松开，未试抬','试抬阶段同步超时'];
const act={observe:'补观测',align:'修正候选',replan:'重规划',aligned:'初筛通过'};
const tags=x=>'<span class="tag '+(x==='observe'?'wait':'')+'">'+act[x]+'</span>';
let current=3,plain=false;const loaded={};
const active=k=>!plain&&$(k).checked;
function layer(ctx,points,color,width=2,dash=[],closed=false){
 if(!points||!points.length)return;ctx.beginPath();points.forEach(([x,y])=>ctx.lineTo(x,y));if(closed)ctx.closePath();ctx.setLineDash(dash);
 ctx.strokeStyle='#0b1d3280';ctx.lineWidth=width+2;ctx.stroke();ctx.strokeStyle=color;ctx.lineWidth=width;ctx.stroke();ctx.setLineDash([]);
}
function dot(c,p,color,r=6){c.beginPath();c.arc(...p,r,0,2*Math.PI);c.fillStyle=color;c.fill();c.strokeStyle='white';c.lineWidth=1.5;c.stroke()}
function draw(v,img,d){
 const can=$(v),c=can.getContext('2d'),h=d.fusion.head;can.width=img.width;can.height=img.height;c.drawImage(img,0,0);
 if(v==='head'){
  if(active('zone'))layer(c,h.search,'#ff922f',3,[9,6],true);
  if(active('depth')){c.fillStyle='#307dffad';for(const p of h.cloud)c.fillRect(...p,3,3)}
  if(active('object'))layer(c,h.polygon,'#02ebc8',4,[],true);
  if(active('goal'))h.tcp_pixels.forEach(p=>dot(c,p,'#eb4567',8));
  return
 }
 const m=d.overlays[v];
 if(!m){if(active('zone'))layer(c,h.passive?.polygon,'#ff922f',2,[8,4],true);return}
 if(active('zone'))layer(c,m.polygon,'#ff922f',2,[7,5],true);
 if(active('object')){layer(c,m.cue?.polygon,'#06e6bd',3,[],true);layer(c,m.axis,'#06e6bd',2,[6,3])}
 if(active('jaw')&&m.cue){let [l,r,y]=m.cue.jaws;for(let x of [l,r])layer(c,[[x,y-45],[x,y+58]],'#b88aff',4);layer(c,[[l,y],[r,y]],'#c59aff',1,[5,5])}
 if(active('goal')){if(m.goal){layer(c,[m.tcp,m.goal],'#ff385d',3);dot(c,m.goal,'#ff385d')}dot(c,m.tcp,'#182f43',4)}
}
function render(){
 let d=cases[current],h=d.fusion.head,A=d.fusion.agreement;
 $('title').innerHTML=names[current]+'　'+tags(d.action);$('reason').textContent=why[current];
 $('outcome').textContent='当时的真实动作　'+later[current]+'　·　'+d.name;
 $('headinfo').textContent=h.surface?'估计板面跨度 '+(h.surface.span_mm??'—')+' mm　名义板长 376 mm'+(A?'　两端余量估计 '+A.end_gap_mm.map(x=>x.toFixed(1)).join(' / ')+' mm':''):'搜索区域深度点 '+h.points+' 个';
 for(let v of views){
  let key=current+v,im=loaded[key]||(loaded[key]=new Image());im.onload=()=>{if(d===cases[current])draw(v,im,d)};
  if(im.complete&&im.naturalWidth)draw(v,im,d);else im.src=d.images[v];
  if(v==='head')continue;
  let m=d.overlays[v],arm=d.review.arms?.[v];
  $(v+'Role').textContent=m?'抓取腕 640 × 480':'旁观腕 640 × 480';
  $(v+'info').textContent=!m?'仅辅助定位，不参与当前抓姿计算':(m.cue?'图像偏心 '+m.cue.center_px.toFixed(1)+' px　':'')+(arm?'平面偏差 '+Math.hypot(...arm.delta_mm).toFixed(1)+' mm　偏角 '+arm.yaw_deg.toFixed(1)+'°':m.goal?'仅作局部测量':'缺可靠米制定位')
 }
 [...$('tabs').children].forEach((el,i)=>el.setAttribute('aria-pressed',i===current));
 [...$('rows').children].forEach((el,i)=>el.classList.toggle('active',i===current));
}
cases.forEach((d,i)=>{
 let b=document.createElement('button');b.innerHTML=names[i]+'<small>'+act[d.action]+'</small>';b.onclick=()=>{current=i;render()};$('tabs').append(b);
 let r=$('rows').insertRow();r.dataset.id=i;r.innerHTML='<td>'+names[i]+'</td><td>补观测</td><td>'+tags(d.action)+'</td><td>'+['-3','3'].map(x=>act[d.sensitivity[x].action]).join(' / ')+'</td><td>'+later[i]+'</td>';r.onclick=b.onclick
});
for(const [n,label] of [['observe','7 个补观测停点'],['other','其余 9 个停点']]){
 const a=timing[n+'_original'],b=timing[n+'_fusion'];let r=$('times').insertRow();
 for(const text of [label,a.median_ms[1],b.median_ms[1],b.p95_ms[1]])r.insertCell().textContent=text
}
$('prev').onclick=()=>{current=(current+6)%7;render()};$('next').onclick=()=>{current=(current+1)%7;render()};
$('plain').onclick=()=>{plain=!plain;$('plain').textContent=plain?'恢复标注':'查看原图';render()};
document.querySelectorAll('input').forEach(t=>t.onchange=()=>{plain=false;$('plain').textContent='查看原图';render()});
views.forEach(v=>$(v).onclick=()=>{const z=$('large');z.width=$(v).width;z.height=$(v).height;z.getContext('2d').drawImage($(v),0,0);$('zoom').showModal()});
$('zoom').onclick=()=>$('zoom').close();render();
</script></html>"""


if __name__=="__main__":
    main()
