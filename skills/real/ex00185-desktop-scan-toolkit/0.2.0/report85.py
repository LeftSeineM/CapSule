from pathlib import Path
import json,hashlib,re
r='run85-20261219-034502-'
p=Path('README.md');s=p.read_text()
section=f"""
## 85 号同一会话跟随测试通过，首根底柱上方暂停 · 0/8

[连续三视角 MP4]({r}continuous.mp4) · [关键帧与每段时间]({r}timeline.json) · [监测统计]({r}stats.json) · [指令与回读]({r}events.jsonl) · [ROS 被动诊断]({r}ros.jsonl) · [CAN]({r}can.log)

<video controls preload="metadata" src="{r}continuous.mp4"></video>

本轮在同一独占 SDK 会话内先开录，再依次启用 SDK 工作模式、关节位置模式，回读确认后做空载测试。两次模式调用成功，左臂第 2 关节请求增加 0.03006 rad，实测增加 0.03106 rad，第 3 关节请求减少 0.02130 rad，实测减少 0.01457 rad。终点最大误差 0.00672 rad。已验证这套启动顺序能带动左臂，未单独隔离上轮不跟随的根因。

从 00:59 左臂小幅测试到 04:43 抵达第一个高位观察点，共 11 段，发送起点至稳定采样合计 30.63 秒，含终点等待。其间约 193.49 秒包含取图、几何复核、规划、交互和通信。11 段最大采样跟随误差 0.02050 rad，最大终点误差 0.01502 rad。三路各约 499 秒，未剪除规划等待。以头部时间为基准，原始图像流与索引独立保存，预览按各自平均帧率转 30 fps，时间对应以原索引为准。开始前另做的只读接入检查及封存后的文件传输未录入。124347 条状态均为 0，监测未触发保护，SDK 已断开并确认释放。此后设备是否保持停姿须重新回读。

![第一个观察位头图]({r}13head.jpg)

![第一个观察位左腕原图]({r}13left.jpg)

末次回算爪尖约 (714.7,348.2,909.3) mm。目标 02 号左前柱未被夹取；右臂未收到运动目标。以左腕为主核对，头部用于检查场景。六个连续姿态的柱顶轮廓拟合对安装参数敏感。仅用柱顶拟合时，九种假设前向修正约 18–42 mm，预测爪尖与手工估计端点差 15–63 px。加入可见爪尖后训练误差降低，但该特征已参与拟合，不能独立验收。以另一根后排柱做留出检查，在近似同高顶面假设下，头部描述链和腕部估计的两柱相对向量差约 (−29.5,−21.3) mm，模长约 36 mm。该差异是跨视角一致性诊断，不是绝对定位误差。两柱尺寸、平面、手工角点、镜头畸变与手眼参数均可能影响结果。未证明指尖落点在两侧，也未验证张开扫掠、接触及支撑，故保持空载高位。后续宜用实际尺度已知、可同时看到多个角点的固定参考物校验局部投影和手眼，再重新核对目标与安全间距。

![腕部视角变化](wrist85_series.jpg)

[腕部拟合]（wrist85_fit.py） · [含爪尖敏感性](fit_joint85.json) · [留出柱检查](holdout85.json) · [留出脚本](holdout85.py) · [模式初始化](session85_candidate.py) · [会话脚本](owner85.py) · [接近执行器](loop85.py) · [视频合成](continuous85.py)

本次执行器只验证闭合空载左臂接近，未接入夹持或双臂协同。原始流位于机器人 /home/xr/cap_runs/{r[:-1]}/ 和当前目录。[头部]({r}head.mjpg) · [左腕]({r}left.mjpg) · [右腕]({r}right.mjpg) · [头部索引]({r}head.jsonl) · [左腕索引]({r}left.jsonl) · [右腕索引]({r}right.jsonl) · [哈希](SHA256SUMS.txt)

""".replace('（wrist85_fit.py）','(wrist85_fit.py)').replace('未被夹取；','未被夹取，')
s=s.split('\n')[0]+'\n'+section+'## 原生归位通过'+s.split('## 原生归位通过',1)[1]
assert all(Path(f).is_file() for f in re.findall(r'\]\(([^)]+)\)',s))
p.write_text(s)
f=Path('SHA256SUMS.txt')
with f.open('w') as w:
 for x in sorted(Path().iterdir()):
  if x.is_file() and x!=f:
   with x.open('rb') as z:h=hashlib.file_digest(z,'sha256').hexdigest()
   w.write(h+'  '+x.name+'\n')
print(len(f.read_text().splitlines()))
