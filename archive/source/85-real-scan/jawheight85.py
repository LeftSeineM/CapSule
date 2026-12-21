from approach85 import *
import approach85 as mod
mod.run='run85-20261219-043900-'
j=current(7);p,b=tcp(j)
print('estimated tip center',p)
z=np.array(json.load(open('quality.json'))['table_z_xy1_m'])
report=[]
for value in [.77878,.7,.6,.5,.42,.38,.34,.3,.24]:
 grip(value);a=[fk(k.replace('_link','_tip_link'))[:3,3] for k in tips];mn=[]
 for k in tips:
  T=fk(k);P=mesh[k]@T[:3,:3].T+T[:3,3]
  mn.append((P[:,2]-np.c_[P[:,:2],np.ones(len(P))]@z).min()*1000)
 rec=dict(grip=value,lowest_mm=mn,gap_mm=np.linalg.norm(a[0]-a[1])*1000,inner_z_mm=[v[2]*1000 for v in a])
 print(value, np.round(mn,1),round(rec['gap_mm'],1),np.round(rec['inner_z_mm'],1));report.append(rec)
Path(mod.run+'jaw_height.json').write_text(json.dumps(report,indent=2))
