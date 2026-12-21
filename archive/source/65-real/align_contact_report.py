"""Local, self-contained annotated wrist viewer. Reads archived files only."""
import base64
from hashlib import sha256
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parent


def jpeg(path):
    return "data:image/jpeg;base64,"+base64.b64encode(path.read_bytes()).decode()


def main():
    report = json.loads((ROOT/"Align_夹持复核.json").read_bytes())
    for record in report["samples"]:
        path = ROOT.parents[1]/record["image"]
        assert sha256(path.read_bytes()).hexdigest() == report["sha256"][record["image"]]
        record["src"] = jpeg(path)
    report["later"] = [jpeg(ROOT/name) for name in ("65_搭塔准备_prepclosefine_right.jpg",
                                                 "65_搭塔准备同步续跑_synclift_head.jpg")]
    out = HTML.replace("CONTACT_DATA",json.dumps(report,ensure_ascii=False))
    (ROOT/"Align_夹持深度与接触区.html").write_text(out,encoding="utf8")


HTML = """<!doctype html><html lang="zh-CN"><meta charset="utf-8"><meta name="viewport" content="width=device-width, initial-scale=1">
<title>Align · 夹持深度与接触区</title><style>
*{box-sizing:border-box}body{margin:0;background:#f3f5f7;color:#142b3b;font:15px/1.65 "Microsoft YaHei UI",sans-serif}
main{max-width:1540px;margin:auto;padding:22px 26px 58px}h1,h2,h3,p,figure{margin:0}h1{font-size:28px}h2{font-size:19px}h3{font-size:16px}small,footer{font-size:13px;color:#546477}.row,.key{display:flex;align-items:center;gap:10px;flex-wrap:wrap}.row{justify-content:space-between}
button,select{font:inherit;cursor:pointer;padding:6px 12px;border:1px solid #c6d1d9;border-radius:8px;color:inherit;background:white}button.active{background:#143647;color:white}button:hover{border-color:#007a67}
section{margin:14px 0;border:1px solid #dce2e6;background:white;border-radius:15px;padding:16px}nav{display:flex;gap:6px;flex-wrap:wrap}
.key{font-size:14px;margin:14px 0 10px}.key i{width:14px;height:12px;border-radius:3px;display:inline-block;margin-right:5px}b{color:#007264}
.gallery{display:grid;grid-template-columns:repeat(3,minmax(0,1fr));gap:14px}
canvas,img{width:100%;display:block;border-radius:8px}canvas{cursor:zoom-in}
figcaption{margin-bottom:7px;display:flex;align-items:center;justify-content:space-between;gap:6px}em{font-style:normal;padding:3px 9px;border-radius:7px;background:#e3f3ef;color:#036951;font-size:13px}
em.alert{background:#ffe9df;color:#a43609}
.metrics{display:grid;grid-template-columns:1fr 1fr 1fr;padding:10px 0 6px;gap:7px}strong{font-size:21px;font-variant-numeric:tabular-nums;display:block}
.meter{height:9px;background:#e6ecf0;border-radius:4px;margin-bottom:8px;overflow:hidden}.meter div{background:#039b89;height:100%}.meter .warn{background:#d65d31}
.note{font-size:14px;padding:11px 13px;background:#f2f6fa;border-radius:9px;margin-top:12px}
.pair{display:grid;grid-template-columns:1fr 1fr;gap:14px;margin:10px 0}.pair img{max-height:350px;object-fit:contain;background:#f3f5f7}
details{padding:8px 0}summary{font-weight:600;cursor:pointer}summary:hover{color:#00816a}a{color:#096071}
dialog{max-width:95vw;background:#162b3d;color:white;border:0;border-radius:14px;padding:14px}
dialog::backdrop{background:#0b1829c9}dialog canvas{width:min(1100px,90vw,105vh);margin-top:10px;cursor:zoom-out}
@media(max-width:950px){main{padding:14px}.gallery,.pair{grid-template-columns:1fr}select{width:100%}h1{font-size:22px}section{padding:13px}}
</style><main>
<header class="row"><div><small>65 号 EX001　/　真机原图离线复核</small><h1>木板进入两指之间有多深？</h1></div><div>人工标记的四例　<b>2 个风险腕均命中　·　另 4 腕未新增拦截</b></div></header>
<section><div class="row"><nav id="nav"></nav><button id="original">查看原图</button></div>
<div class="key"><span><i style="background:#07b89f"></i>投影可覆盖区</span><span><i style="background:#ef6a41"></i>未覆盖部分</span><span><i style="background:#7871dc"></i>夹指内缘</span><span><i style="background:#e9ae21"></i>板端或深度下界</span><small>白色虚线为测量基准　·　点击图片放大</small></div>
<div class="gallery" id="cards"></div>
<div id="explain" class="note"></div></section>
<section><h2>D 的后续回执</h2><p>第一次试抬报同步超时。两段记录间隔约 125 秒，右爪开度均为 0.4782 rad，右臂关节最大变化约 0.00038 rad。后续同步试抬、搬运和落板均有成功回执。记录空档内的接触情况无法独立确认。</p>
<details><summary>对比合爪后和续跑试抬的照片</summary><div class="pair"><figure><figcaption>合爪后 · 右腕</figcaption><img id="closed"></figure><figure><figcaption>后续试抬 · 头部</figcaption><img id="lift"></figure></div></details></section>
<section><div class="row"><h2>逐腕查看全部 34 张存档</h2><select id="choice"></select></div><div class="gallery" id="all" style="margin-top:12px"></div>
<p class="note">首次 16 个停点有 22 张抓取腕图。另取 10 个停点的 12 张历史腕图。没有独立标签的照片只能统计告警，不能当成已知正确的负样本。长板重抓曾在试抬时发生夹持变化，这个抓前指标没有预警。</p></section>
<section><h2>读数口径</h2>
<p>沿木块两条边各取一段参考区域，评估两指内侧和物块轮廓共同覆盖的部分。窗口长度按名义厚度与物宽三分之一的较小值估计，窗口宽度取长度的一半。覆盖率取两侧较小值。伸入深度取从夹指基准到物块近端的较短像素距离。若木纹连续覆盖整段，图上标注下界。</p>
<p>倾斜项用关节正解算出沿夹爪闭合轴跨过名义物宽时的理论高差。浅入时，弱侧覆盖小于三分之一，或弱侧覆盖小于 75% 且高差大于名义厚度，提示重新规划。阈值来自开发样本。图像投影不能测得夹持力或真实三维接触面积。单项未报警仍须通过原有对齐和试抬验收。</p></section>
<footer><a href="Align_夹持复核.json">数据与校验值</a>　·　<a href="Align_四例待判断.html">四例三视角</a></footer>
<dialog id="box"><div class="row"><span id="which"></span><button id="toggle">切换标注</button><button id="exit">关闭</button></div><canvas id="large"></canvas></dialog></main>
<script>
const data=CONTACT_DATA, samples=data.samples, $=id=>document.getElementById(id), imgs={};
let selected=0,plain=false,zoom=null;
const sets=[
 ['右手对照', [['inboardtouch','right','历史试抬通过'],['wristtouch','right','C · 新腕姿'],['prepfinetouch','right','D · 精调']], '成功对照与 C 的右腕距板端都约 36 mm。C 的弱侧可覆盖区更小，闭合轴倾斜更大。D 的右侧可见面积更少。'],
 ['C / D 左手',[['inboardtouch','left','历史试抬通过'],['wristtouch','left','C · 左手'],['prepfinetouch','left','D · 左手']],'C 左腕也存在较大倾斜，但板面沿两边延伸超过参考区域。倾斜一项不会触发包入不足。'],
 ['A / B 左手',[['touchone','left','A · 左底柱'],['frontlefttouch','left','B · 前侧左柱']],'两个停点后续均有试抬成功回执，包入筛查没有新增拦截。'],
 ['额外提示',[['preptouch','right','精调前 · 右手'],['prepfinetouch','right','精调后 · 右手'],['retryboard','right','曾出现试抬异常']],'精调前右腕也触发提示，随后在规划阶段遇到双手间距约束，无法断定是否误报。最右一例说明还要靠试抬反馈识别失握。']
];
const get=(name,side)=>samples.find(r=>r.name.endsWith('_'+name)&&r.side===side);
const label=r=>r.report.status==='adjust'?'需要调整':r.report.status==='unknown'?'证据不足':'本项未拦截';
function draw(c,r){
 let im=imgs[r.image];if(!im?.naturalWidth)return;
 c.width=im.naturalWidth;c.height=im.naturalHeight;let ctx=c.getContext('2d');ctx.drawImage(im,0,0);
 const m=r.report;if(plain||!m.pads)return;
 function path(pts,color,w=2,dash=[],fill=''){
  if(!pts.length)return; ctx.beginPath();pts.forEach(p=>ctx.lineTo(...p));if(fill){ctx.closePath();ctx.fillStyle=fill;ctx.fill()}
  ctx.setLineDash(dash);ctx.strokeStyle='#172432a0';ctx.lineWidth=w+2;ctx.stroke();ctx.strokeStyle=color;ctx.lineWidth=w;ctx.stroke();ctx.setLineDash([]);
 }
 let [l,h,y]=m.jaws;
 path(r.cue.polygon.slice(0,2),'#f0f7ff',1,[6,5]);
 for(let i of [0,1]){let p=m.pads[i];path([r.cue.polygon[i],p.window[0]],'#00e8cb',2,[6,4]);path(p.window,'#ff7541',2,[],'#ff5b33ad');path(p.usable,'#00ebc5',2,[],'#00e2bcbd')}
 path([[l,y],[h,y]],'#fff',2,[6,4]);for(let x of [l,h])path([[x,y-42],[x,y+76]],'#ad8bff',3);
 path(m.end,'#ffe359',3,m.lower_bound?[4,5]:[]);
 for(let i of [0,1]){let x=i===0?l-49:h+4;ctx.fillStyle='#102539e8';ctx.fillRect(x,y+23,47,26);ctx.fillStyle='white';ctx.font='bold 16px Arial';ctx.fillText(Math.round(100*m.pads[i].coverage)+'%',x+3,y+42)}
}
function card(parent,r,title){
 let f=document.createElement('figure'),m=r.report,flag=m.status==='adjust';
 f.innerHTML='<figcaption><h3>'+title+'</h3><em class="'+(flag?'alert':'')+'">'+label(r)+'</em></figcaption><canvas></canvas>';
 if(m.pads)f.innerHTML+='<div class="metrics"><div><small>伸入 / px</small><strong>'+(m.lower_bound?'≥':'')+m.depth_px.toFixed(1)+'</strong></div><div><small>弱侧覆盖</small><strong>'+Math.round(m.coverage*100)+'%</strong></div><div><small>理论高差 / mm</small><strong>'+m.projected_height_difference_mm.toFixed(1)+'</strong></div></div><div class="meter"><div class="'+(flag?'warn':'')+'" style="width:'+m.coverage*100+'%"></div></div>';
 parent.append(f);
 let c=f.querySelector('canvas');c.onclick=()=>{zoom=r;$('which').textContent=title+' · '+label(r);draw($('large'),r);$('box').showModal()};
 let im=imgs[r.image]||(imgs[r.image]=new Image());if(im.naturalWidth)draw(c,r);else{im.addEventListener('load',()=>draw(c,r),{once:true});im.src=r.src}
}
function render(){
 $('cards').replaceChildren();let [_,items,note]=sets[selected];
 items.forEach(([name,side,title])=>card($('cards'),get(name,side),title));$('explain').textContent=note;
 $('all').replaceChildren();let row=samples[+$('choice').value];samples.filter(r=>r.name===row.name).forEach(r=>card($('all'),r,r.side==='left'?'左手':'右手'));
 [...$('nav').children].forEach((b,i)=>b.classList.toggle('active',selected===i));$('original').textContent=plain?'显示标注':'查看原图';
 if(zoom)draw($('large'),zoom);
}
sets.forEach(([key],i)=>{let b=document.createElement('button');b.textContent=key;b.onclick=()=>{selected=i;render()};$('nav').append(b)});
samples.forEach((r,i)=>{if(i&&samples[i-1].name===r.name)return;$('choice').add(new Option(r.group+'  '+r.name,i))});
$('choice').onchange=render;$('toggle').onclick=$('original').onclick=()=>{plain=!plain;render()};
$('exit').onclick=$('large').onclick=()=>$('box').close();$('box').onclose=()=>zoom=null;
$('closed').src=data.later[0];$('lift').src=data.later[1];render();
</script></html>"""


if __name__ == "__main__":
    main()
