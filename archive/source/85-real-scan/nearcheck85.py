from approach85 import *
import approach85 as mod
mod.run='run85-20261219-043900-'
j=current(3);p,b=tcp(j)
pts=[np.array(trimesh.load('obj%02d.ply'%i).vertices) for i in (2,6)]
sh=np.r_[json.load(open('quality.json'))['shift_mm']]/1000
a=np.array([.238902,2.187407,-1.584937,.500366,-.078218,.18692])
rep=validate(np.linspace(j,a,12))
def check(x):
 tcp(x)
 return [[round(float(np.linalg.norm(np.maximum(0,np.maximum(bounds(k)[0]-c-shift,c+shift-bounds(k)[1])),axis=1).min()*1000),2) for c in pts for shift in (0,sh)] for k in tips]
print('initial',check(j));print('candidate',check(a))
rep['bias']=[]
for e in [-.02,-.01,0,.01,.02,.03]:
 x=a.copy();x[3]+=e; dif=(tcp(x)[0]-p)*1000
 print(e,dif.round(1),check(x));rep['bias'].append([e,dif.tolist(),check(x)])
Path('near85_clearance.json').write_text(json.dumps(rep))
