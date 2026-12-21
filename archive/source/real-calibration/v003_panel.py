from figures import *
from v002_eval import Series
from v003_audit import LOCK
from zipfile import ZipFile
def run():
 z=Series()
 pkt,raw=z.measurements('fixed')[0]
 audit=load(ROOT/'v003_result.json')
 assert audit['candidate_hash']==LOCK
 with ZipFile(ROOT/'v003_originals.zip') as data:
  obj=json.loads(data.read('v003_static/records.json'))['records'][2]
  dark={s:data.read('v003_static/'+v['file'])for s,v in obj['frames'].items()}
  sample=next(r['static_wrench'] for r in json.loads(data.read('v003_static/records.json'))['records'] if 'static_wrench'in r)
 fig=plt.figure(figsize=(13,8.0))
 title(fig,'65 号白桌  /  低照度下的冻结验收','同一工作区，两个时段。原始图按相同尺度展示。候选冻结后五帧均未通过场景完整性和亮度自检。')
 layout=fig.add_gridspec(2,2,left=.065,right=.96,top=.79,bottom=.115,hspace=.40,wspace=.22,height_ratios=[1.15,1])
 for j,(f,n) in enumerate([(raw,'前一轮白桌'),(dark,'本轮白桌')]):
  im=rgb(f['head']);ax=fig.add_subplot(layout[0,j]);ax.imshow(im[:,:,::-1]);ax.set_axis_off()
  ax.set_title(n+'   ·   头图灰度中位数 '+str(int(np.median(cv2.cvtColor(im,cv2.COLOR_BGR2GRAY)))))
 for j,side in enumerate(['left','right']):
  stream=sample[side+'_world']['values'];x=np.array([r[1] for r in stream]);y=np.array([r[5] for r in stream])
  ax=fig.add_subplot(layout[1,j]);ax.plot(x-x[0],y,lw=.85,color=[GREEN,BLUE][j]);ax.grid(alpha=.17)
  ax.axhline(np.median(y),linestyle='--',linewidth=1,color='#29394a')
  ax.set_xlabel('设备时间（秒）');ax.set_ylabel('原始 Z 分量')
  ax.set_title(['左臂','右臂'][j]+'  /  空载静止，中位数 '+f'{np.median(y):.2f}')
 finish(fig,'v003_check.png','两侧纵轴各自缩放。SDK 的 world 系外力读数未核实单位、重力补偿和零点。未加载或触桌，不能从这段静止数据确定接触阈值。')
if __name__=='__main__':run()
