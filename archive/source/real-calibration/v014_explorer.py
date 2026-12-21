"""Standalone clickable 5 mm surface diagnostic."""

from datasets import *
from table65 import read
import base64

m = read(ROOT / "v014_markerless.npz")


def payload(key):
    x = m[key][:, ::-1][::-1].ravel()
    return np.where(np.isfinite(x), np.round(x, 3), -9999).tolist()


values = {key: payload(key) for key in ["status", "z", "mad", "n", "table", "delta"]}
values["p"] = m["plane"].tolist()
html = """<!DOCTYPE html><html lang=zh-CN><meta charset=utf-8><meta name=viewport content="width=device-width,initial-scale=1"><title>65 号 · 桌面测量</title>
<style>
*{box-sizing:border-box}body{background:#eaf0f4;color:#162e42;font:15px "Microsoft YaHei",sans-serif;margin:0}main{max-width:1170px;margin:24px auto;padding:0 18px}header{display:flex;align-items:center;justify-content:space-between;gap:12px;flex-wrap:wrap}h1{font-size:27px;margin:10px 0}p{line-height:1.7;margin:7px 0;color:#476178}small{letter-spacing:1px;color:#427575}section{margin:17px 0;background:white;border-radius:12px;padding:22px}
button,input{font:inherit;border:1px solid #bfcfdc;border-radius:6px;color:inherit;padding:8px;background:white}button{cursor:pointer}button.active{background:#085b62;color:white}input{max-width:90px}.top,.row{display:flex;gap:10px;align-items:center;flex-wrap:wrap}.top{justify-content:space-between}.map{position:relative;margin:14px 0 8px}canvas{display:block;width:100%;aspect-ratio:2/1;cursor:crosshair;image-rendering:pixelated}#pin{position:absolute;pointer-events:none;height:17px;width:17px;border:3px solid white;border-radius:50%;box-shadow:0 0 0 2px #112839;transform:translate(-50%,-50%)}.legend{display:flex;gap:15px;flex-wrap:wrap;font-size:13px}.sw{display:inline-block;width:13px;height:13px;margin-right:5px;vertical-align:-2px;border-radius:3px}.cards{display:grid;grid-template-columns:repeat(auto-fit,minmax(110px,1fr));gap:12px;margin:15px 0 0}.cards div{background:#eef4f5;padding:13px;border-radius:7px;color:#3a596e}.cards strong{font-size:21px;display:block;color:#133549;margin-top:8px}summary{cursor:pointer}img{width:100%}#msg{font-weight:bold;color:#9d471e}</style>
<main><header><div><small>EX001   /   65   ·   v014   /   离线快照</small><h1>白桌高度查询</h1></div><div class=row><button id=type class=active>测量状态</button><button id=height>相对高度</button><button id=noise>帧间波动</button></div></header>
<p>点击地图或输入毫米坐标。上方为远端 X = 950，下方为近端 X = 350。左边 Y = +600，右边 Y = −600。</p>
<section><div class=top><form class=row id=xy><label>X <input type=number step=any id=x value=540 required></label><label>Y <input type=number step=any id=y value=0 required></label><button>查询</button></form><div class=row><button data-x=540>白桌</button><button data-x=840>长板</button><button data-x=865>缺测示例</button></div></div>
<div class=map><canvas width=240 height=120 id=map></canvas><div id=pin></div></div><div id=legend class=legend></div><div class=cards id=stats></div><p id=msg></p></section>
<p>5 mm 为采样格宽。平面高度是拟合值，表面高度取该格的深度中位数。灰色区域未知。波动按 1.4826 × MAD 估计，零波动也可能来自深度量化。该快照不连接设备，不能指示运动净空。</p>
<details><summary>查看撤板后实拍与三组角点</summary><img src="data:image/png;base64,IMG1"><img src="data:image/png;base64,IMG2"></details></main>
<script>const D=DATA,el=id=>document.getElementById(id),C=el('map'),ctx=C.getContext('2d'),names=['缺测','桌面','凸起','低于平面','混合','高处遮挡'],colors=['#d9e2e9','#4daba4','#ec8948','#5d6fb3','#bd5761','#294055'];
function paint(k){
 for(const id of ['type','height','noise'])el(id).classList.toggle('active',id===k)
 for(let i=0;i<28800;i++){const s=D.status[i];let c=colors[s];if(k!=='type'){c='#d9e2e9';if(s===1||s===2){const z=k==='height'?(D.delta[i]+4)/46:D.mad[i]/3;c='hsl('+(214-200*Math.max(0,Math.min(1,z)))+',65%,46%)'}}ctx.fillStyle=c;ctx.fillRect(i%240,Math.floor(i/240),1,1)}
 el('legend').innerHTML=k==='type'?names.map((n,j)=>'<span><i class=sw style="background:'+colors[j]+'"></i>'+n+'</span>').join(''):'<span style="background:linear-gradient(90deg,#2966c0,#29bc3b,#c34729);width:160px"></span>'+(k==='height'?'蓝 −4 至红 +42 mm':'蓝 0 至红 3 mm')+'　灰色无可靠值'
}
function show(x,y){
 const msg=el('msg'),pin=el('pin')
 if(!(x>=350&&x<950&&y>=-600&&y<600)){msg.textContent='超出已建图区域';el('stats').innerHTML='';pin.hidden=true;return}
 const col=239-Math.floor((y+600)/5),row=119-Math.floor((x-350)/5),i=row*240+col,s=D.status[i],ok=s===1||s===2
 pin.hidden=false;pin.style.left=(col+.5)/240*100+'%';pin.style.top=(row+.5)/120*100+'%'
 const plane=D.p[2]+(x-600)*D.p[0]/100+y*D.p[1]/100
 el('stats').innerHTML=[['状态',names[s]],['平面 mm',plane.toFixed(2)],['实测表面 mm',ok?D.z[i].toFixed(2):'未知'],['相对高度 mm',ok?D.delta[i].toFixed(2):'未知'],['波动 mm',ok?D.mad[i].toFixed(2):'未知'],['有读数的帧',D.n[i]+' / 6']].map(a=>'<div>'+a[0]+'<strong>'+a[1]+'</strong></div>').join('')
 msg.textContent=ok?'':'该格不得用桌面拟合值替代实测表面。'
}
function choose(x,y){el('x').value=x;el('y').value=y;show(x,y)}
C.onclick=e=>{const b=C.getBoundingClientRect();choose(947.5-5*Math.min(119,Math.floor((e.clientY-b.top)/b.height*120)),597.5-5*Math.min(239,Math.floor((e.clientX-b.left)/b.width*240)))}
el('xy').onsubmit=e=>{e.preventDefault();show(+el('x').value,+el('y').value)}
for(const b of document.querySelectorAll('[data-x]'))b.onclick=()=>choose(+b.dataset.x,0)
for(const k of ['type','height','noise'])el(k).onclick=()=>paint(k)
paint('type');choose(540,0)
</script></html>"""
for i, k in enumerate(["map", "corners"], 1):
    html = html.replace(
        "IMG" + str(i), base64.b64encode((ROOT / f"v014_{k}.png").read_bytes()).decode()
    )
(ROOT / "v014_explorer.html").write_text(
    html.replace(
        "D=DATA", "D=" + json.dumps(values, separators=(",", ":"), allow_nan=False)
    ),
    encoding="utf8",
)
