"""EX001 65 offline USB incident correlation. Input is the two non-overlapping kernel log rotations."""
from pathlib import Path
import re,json,zipfile,hashlib,datetime as dt,statistics as st
R=Path(__file__).resolve().parent
A=R.parents[1]/'.tmp/height65_dec19/v009'
def ts(line):
 return dt.datetime.fromisoformat(line.split(' ')[0]).timestamp()
def match():
 lines=sorted([x for name in ('kern.log.1','kern.log','hub_kern.log.1','hub_kern.log') for x in (A/(name+'.txt')).read_text(encoding='utf8').splitlines() if x.startswith('2026-')])
 events=[]
 for x in lines:
  if 'usb 3-1.4: USB disconnect' not in x:continue
  t=ts(x)
  def pick(text,lo,hi,last=False):
   vs=[v for v in lines if text in v and lo<=ts(v)-t<=hi]
   if vs:return vs[-1 if last else 0].split(' ')[0]
  def delta(b,a):
   if b and a:return round(ts(b)-ts(a),6)
  ref=x.split(' ')[0]
  audio=pick('usb 3-1.3: USB disconnect',-10,0,True)
  disabled3=pick('usb 3-1-port3: disabled by hub',-10,0,True)
  disabled4=pick('usb 3-1-port4: disabled by hub',-.15,.15)
  err=pick('pcan_usb_write_notify',-9,0)
  restore=pick('registered CAN-FD netdevice can3 ',0,12)
  events.append(dict(audio_loss=audio,hub3_disabled=disabled3,usb_can_write_error=err,hub4_disabled=disabled4,can_adapter_loss=ref,registered_again=restore,delay_s=delta(ref,audio),audio_to_driver_error_s=delta(err,audio),other_can_adapter_loss=pick('usb 3-4.1: USB disconnect',-10,10)))
 dt1=[x['delay_s']for x in events if x['delay_s']!=None]
 fields=['hub3_disabled','hub4_disabled','audio_loss','usb_can_write_error','registered_again','other_can_adapter_loss']
 return dict(total=len(events),coincident={k:sum(x[k]!=None for x in events)for k in fields},range_s=[min(dt1),st.median(dt1),max(dt1)],events=events,scope="kernel entries available from two rotations. Board-level cause not confirmed.")
if __name__=='__main__':
 results=match()
 print({k:v for k,v in results.items() if k!='events'})
 print(results['events'][-1])
 (R/'v009_usb.json').write_text(json.dumps(results,indent=1))
 import matplotlib
 matplotlib.use('Agg')
 import matplotlib.pyplot as plt
 plt.rcParams.update({'font.family':'Microsoft YaHei','axes.unicode_minus':False})
 fig,ax=plt.subplots(figsize=(10.8,4.85),dpi=134,facecolor='#f4f7fa')
 fig.subplots_adjust(left=.20,right=.96,top=.75,bottom=.20)
 for i,row in enumerate(results['events']):
  x=row['delay_s'];a=row['audio_to_driver_error_s']
  ax.plot([0,x],[i,i],lw=1.4,color='#a5bcc8')
  for v,col,lab in [(0,'#247d79','音频 USB 断开'),(a,'#d67b21','PCAN 写入报错'),(x,'#b03b41','升降 USB-CAN 断开')]:
   if v is not None:ax.scatter([v],[i],color=col,s=31,label=lab if i==0 else None,zorder=3)
 ax.set_yticks(range(len(results['events'])),[x['can_adapter_loss'][5:19].replace('T','  ') for x in results['events']],fontsize=9)
 ax.invert_yaxis();ax.set_xlim(-.14,4.65);ax.set_xlabel('相对最近一次音频 USB 断开的秒数')
 ax.spines[:].set_visible(False);ax.grid(axis='x',color='#e1e7ef');ax.tick_params(length=0,pad=6)
 ax.legend(ncol=3,loc='lower left',bbox_to_anchor=(0,1.01),frameon=False)
 fig.text(.055,.914,'65 号  /  同一 USB 集线器的两个端口重复掉线',weight='bold',size=16,color='#19344a')
 fig.text(.055,.045,'设备内核日志，按北京时间排列。橙点来自驱动日志，红点是系统登记断开的时间。先后关系不能单独确定物理原因。',size=9,color='#3c586b')
 fig.savefig(R/'v009_usb.png')
