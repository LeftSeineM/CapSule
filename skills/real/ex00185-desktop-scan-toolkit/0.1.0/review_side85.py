from corner85 import *
from approach85 import *
import approach85 as mod
mod.run='run85-20261219-043900-'
coef=np.array(json.load(open('quality.json'))['table_z_xy1_m'])
history=[];results={}
for idx in range(11):
 state=json.load(open(mod.run+str(idx)+'.json'))['state'];s=current(idx);tcp0,R0=tcp(s)
 height=1000*(tcp0[2]-np.r_[tcp0[:2],1]@coef)
 row=dict(view=idx,tip_mm=(tcp0*1000).tolist(),nominal_height_above_plane_mm=height,lowest_mm=[float(bounds(k)[0,2]*1000) for k in tips])
 if history:row['delta_mm']=(tcp0*1000-history[-1]['tip_mm']).tolist()
 history.append(row)
 if idx in (9,10):
  c=output[idx];a=c['hits'][0]
  ob={**a,'grip':state['joints']['left_arm_gripper'],'jaw_z':height/1000}
  ob['wood_between']=bool(c['valid'] and abs(a['off'])<.26*a['span'] and 73<a['width']<145 and a['pixels']>11000 and 110<a['top']<209 and 274<a['bottom']<409)
  ob['qualified']=fn['qualified'](ob)
  results[idx]=ob
print(results)
Path(mod.run+'review.json').write_text(json.dumps(dict(timeline=history,legacy_checks=results,scope='offline only, changed segmentation and 85 nominal TCP'),default=float,indent=2))
print('net',np.subtract(history[-1]['tip_mm'],history[1]['tip_mm']))
