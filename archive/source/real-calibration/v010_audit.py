"""Replay only. Analyze planned air interruption and static depth. No transport."""
from datasets import *
from v005_wrench import change
from v004_local import profile,table_at
from v004_height import depth_geometry
from v003_audit import video
import shutil,matplotlib
matplotlib.use('Agg')
import matplotlib.pyplot as plt
S=W/'.tmp/height65_dec19'
Z=S/'v009';L=S/'v010_live';I=S.parent/'prove65-new0821/init-runs/selfcal65-v009-init'
r=load(L/'air/report.json')
evt=load(Z/'air.events')
t0=r['stop_request']
rows=list(map(json.loads,(Z/'air.states').read_bytes().splitlines()))
q=np.array([a[2]for a in rows]);tt=np.array([a[:2]for a in rows])-t0;t=tt.mean(axis=1)
pts=np.array([fk(0,x[:6])[0]*1000 for x in q])
z=pts[:,2];down=np.median(z[t<-2.2])-z
i=np.where(tt[:,1]<=0)[0][-1];j=np.where(tt[:,0]>=0)[0][0]
f=np.array(list(map(json.loads,(Z/'air.force').read_bytes().splitlines())))
tf=f[:,0]-t0

assert r['stop_reason']=='sample' and r['stop_reply']['busy'] and r['reply']['stopped']
assert r['reply']['error']=='stopped by operator' and not r.get('fault')
assert len([a for a in evt if a[2:] == ['stop','call']])==1
assert np.all(np.diff(t)>0) and np.all(np.diff(tf)>0)
sent=np.array([a[0]for a in evt if a[2:]==['send','call']])
returned=np.array([a[0]for a in evt if a[2:]==['send','return']])
assert len(sent)==len(returned) and max(returned)<t0
assert max(abs(q[:,6:]-q[0,6:]).ravel())<.006
assert not list(L.glob('*.submitted'))
steps=[json.loads(a)for a in (L/'steps.jsonl').read_bytes().splitlines()]
start=[a['id']for a in steps if a['event']=='begin']
assert start==[a['id']for a in steps if a['event']=='end'] and len(start)==2
assert steps[-1]['event']=='service_finish'
c=load(L/'finish/report.json')['sealed']['recording'];assert c['complete']and not c['errors']
for name in ('air.events','air.force','air.states'):assert digest(L/'originals'/name)==digest(Z/name)
p=profile()['slopes_mm_per_100_and_intercept'];n=np.r_[-np.array(p[:2])/100,1.];n/=np.linalg.norm(n)
fn=f[:,2:]@n
a=change(f[:,1],fn);b=change(f[:,1],fn,base=100)
def latency(v):
 return None if v['first_sample'] is None else (f[v['first_sample'],0]-r['request_time'])*1000
initial=np.median(z[t<-2.2]);last_change=np.where(np.abs(np.diff(down))>.001)[0][-1]+1
report=dict(serial=c['serial'],planned=load(L/'air_plan.json')['info'],air_sdk_s=r['reply']['elapsed_s'],triggers=1,stop_request_s=t0,software_ack_ms=(r['stop_ack']-t0)*1000,stop_received_ms=(evt[-2][0]-t0)*1000,executor_end_ms=(r['reply_time']-t0)*1000,sent=len(sent),last_send_return_ms=(returned[-1]-t0)*1000,encoder_count=len(t),gap_max_ms=np.diff(t).max()*1000,complete_before_ms=tt[i]*1000,complete_after_ms=tt[j]*1000,before_mm=down[i],after_mm=down[j],max_down_mm=down[t>0].max(),post_motion_mm_using_before=down[t>0].max()-down[i],post_motion_mm_using_after=down[t>0].max()-down[j],last_nonzero_read_s=t[last_change],pre_stop_fit_mm_per_s=np.polyfit(t[(t>-.35)&(t<0)],down[(t>-.35)&(t<0)],1)[0],right_max_delta_rad=abs(q[:,6:]-q[0,6:]).max(),trace_s=t.tolist(),trace_down_mm=down.tolist(),force=dict(n=len(tf),min_raw=fn.min(),max_raw=fn.max(),before_raw=np.median(fn[tf<-2.2]),after_raw=np.median(fn[tf>1]),v005_offline=a,original_flag_ms=latency(a),strictly_pre_motion=b,early_flag_ms=latency(b)),actual_contact=False,absolute_stopping_bound_mm=None,calibration_release=False,full_video=c)
review=[]
for phase in ['pre','air','still','home']:
 rows=load(L/phase/'records.json')['records']
 for row in rows:
  raw={k:(L/phase/v['file']).read_bytes()for k,v in row['frames'].items()}
  assert all(hashlib.sha256(v).hexdigest()==row['frames'][k]['sha256']for k,v in raw.items())
  d=decode_depth(raw['depth']);geo=depth_geometry(d)
  pts=(geo.origin+geo.rays*d[:,:,None]).reshape(-1,3)
  local=pts[(np.linalg.norm(pts[:,:2]-[524,264],axis=1)<55)&(pts[:,2]>730)&(pts[:,2]<765)]
  assert len(local)>800
  m=table_at(c['serial'],row['state'],d,[524,264])
  review.append(dict(phase=phase,lift_m=row['state']['lift_m'],skew_ms=np.ptp([v['stamp_s']for v in row['frames'].values()])*1000,depth_mm=np.median(local[:,2]),depth_check=m,fk_delta_mm=initial-fk(0,row['state']['q'][:6])[0][2]*1000))
report['observations']=review
report['home']=load(L/'home/report.json')['reply']
assert report['home']['outcome']=='home' and abs(report['home']['state']['lift_m']-.5)<.004
report['init']=load(I/'result.json')['initialization']['lift']
report['can_after']=load(Z/'can_after.json')
save(ROOT/'v010_result.json',report)
print('distance',down[i],down[j],down.max(),t[last_change],len(t),len(tf),latency(a),latency(b))
print('depth',len(review),np.percentile([v['depth_mm']for v in review],[0,50,100]),np.percentile([v['depth_check']['residual_p95_mm']for v in review],[0,50,100]),max(v['skew_ms']for v in review))
for k in ('air','home'):shutil.copyfile(L/k/'preview.jpg',ROOT/('v010_'+k+'.jpg'))
plt.rcParams.update({'font.family':'Microsoft YaHei','font.size':10,'axes.unicode_minus':False})
fig,axes=plt.subplots(1,2,figsize=(12.3,4.85),dpi=125,facecolor='#f4f7fa')
fig.subplots_adjust(left=.073,right=.97,top=.745,bottom=.24,wspace=.26)
fig.text(.055,.89,'65 号   /   左臂空中低速下行与中途停止',size=17,weight='bold',color='#15354b')
fig.text(.055,.799,'真实空载试验 1 次   ·   0 秒为停止请求发出时刻   ·   右臂保持   ·   无桌面接触',color='#486078')
for ax in axes:
 ax.set_xlim(-2.6,5.38);ax.set_xlabel('相对停止请求的时间 / 秒');ax.grid(axis='y',color='#dce6ef');ax.spines[:].set_visible(False)
 ax.axvline(0,color='#be502a',ls='--',lw=1.4)
axes[0].plot(t,down,color='#16776f',lw=1.7);axes[0].set_ylabel('左末端下行量 / mm（关节回算）')
axes[0].scatter([t[i],t[last_change]],[down[i],down[last_change]],color='#ba502c',s=22,zorder=3)
axes[0].text(.18,4.65,'停止前末次完整回读  %.2f mm'%down[i],color='#7e442b')
axes[0].text(.18,3.55,'后续最大下行量       %.2f mm'%down.max(),color='#7e442b')
axes[1].plot(tf,fn,color='#245d99',lw=1.1)
axes[1].set_ylabel('桌面法向外力估计 / 原始值')
axes[1].scatter([tf[a['first_sample']]],[fn[a['first_sample']]],color='#b94728',s=30,zorder=3)
axes[1].annotate('空中已触发旧判据',xy=(tf[a['first_sample']],fn[a['first_sample']]),xytext=(.35,7.3),arrowprops={'arrowstyle':'->','color':'#923a20'},color='#923a20')
fig.text(.055,.047,'约 1.07 mm 是相对于停止前末次完整采样的变化。传感器有离散采样和延迟，不能据此给出真实制动距离上界。',fontsize=9,color='#4a6076')
fig.savefig(ROOT/'v010_result.png')
