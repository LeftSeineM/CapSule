from pathlib import Path
import hashlib,json,re
a='run85-20261219-042109-';b='run85-20261219-042811-'
p=Path('README.md');s=p.read_text()
A,B=[json.load(open(r+'stats.json')) for r in [a,b]]
gap=B['head']['start']-A['head']['end']
new=f"""
## 复位后重新接近首柱，横向基本对中，夹持高度未到 · 0/8

用户报告复位成功后，SDK 确认双臂已收回，左臂第 2 关节为 0.00403 rad。此前 8 秒内未动的记录保留，实际归位时刻与原因未拍到。[复位确认](check-20261219-041938-sdk.txt) · [头图](check-20261219-041938-head.jpg)

本轮在首柱上方由左腕判断两指间的横向偏移，头部检查大范围路径、邻件及线束。先检查是否有足够且安全的指片与柱侧重叠，再决定是否还需要精调。当前手指估计高于柱顶 44–47 mm，尚无有效侧面夹持区域，未闭爪、未试抬。末次升降柱约 0.500 m，左爪约 0.779 rad，空载。已关闭会话。

![左腕对中对比](wrist85_progress.jpg)

从左上到右下为初始、第一次横移、第二次横移、最后观察。青线来自旧算法 tower_signals.fingers 的双指中线，黄色为人工标注柱顶。横向绝对偏差约 41、25、5.5、0 像素。末帧仅表示在该标注精度下横向对中，不能证明三维夹持成功。木纹背景使原有颜色筛选未能分离目标。[标注与回读](wrist85_progress.json) · [对照脚本](wrist85_progress.py) · [最后左腕原图]({b}8left.jpg) · [头图]({b}8head.jpg)

三帧可见柱顶深度中位高度约 788–789 mm，局部桌面拟合约 754.5 mm，按关节和夹爪模型回算两指最低点约 833、835 mm。使用 85 号已有内外参，深度和运动学的系统误差未消除。外侧黑色指片投影区出现桌面与绿色块附近深度，线束投影也有多层深度，不把这些读数当作指片或线束的直接高度。尚未确认下一段最低点净空。估计高度差不是下压指令。[高度结果](height85-check.json) · [计算](height85.py) · [深度诊断](depth_guard85.py)

[第一段张爪与接近]({a}continuous.mp4) · [第二段腕部对中与下降]({b}continuous.mp4) · [第一段回读]({a}events.jsonl) · [第二段回读]({b}events.jsonl) · [第一段统计]({a}stats.json) · [第二段统计]({b}stats.json)

<video controls preload="metadata" src="{a}continuous.mp4"></video>
<video controls preload="metadata" src="{b}continuous.mp4"></video>

两段头部原始流分别覆盖 {A['head']['span_s']:.1f} 和 {B['head']['span_s']:.1f} 秒，动作执行含稳定检查约 {A['arm_seconds']+B['arm_seconds']:.2f} 秒。第一次横移回算约 14 mm，第 5 关节未跟随小目标，触发单段停止，停后重新核对并固定该关节目标再做第二次横移。段内含规划等待，段间有 {gap:.1f} 秒未连续录制。三路原件均已核对设备端 SHA。30 mm 下降段回算约 30.4 mm，尚无整体提速对照。

"""
s=s.split('\n')[0]+'\n'+new+s.split('\n',1)[1]
assert all(Path(x).exists() for x in re.findall(r'\]\(([^)]+)\)',s))
p.write_text(s)
f=Path('SHA256SUMS.txt')
with f.open('w') as dst:
 for x in sorted(Path().iterdir()):
  if x.is_file() and x!=f:
   with x.open('rb') as z:h=hashlib.file_digest(z,'sha256').hexdigest()
   dst.write(h+'  '+x.name+'\n')
print(gap)
