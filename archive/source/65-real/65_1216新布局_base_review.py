from paths import *
from tower_signals import depth_patches
from tower_support import board_surface
from tower_offline import relative_goal,task
from itertools import combinations
folder=m/'post-runs/base-check11'
out=[]
for id in ['s001','s002']:
 f,objs=scan(folder,id);print(f,[(p['kind'],np.round(p['center'],4).tolist()) for p in objs]);dep=decode_depth((folder/(id+'_depth.bin')).read_bytes());p=depth_patches(dep,1000*f+33,35);print('supports',[(np.round(x['center'],1),np.round(x['extent'],1)) for x in p if abs(x['center'][1])<220]);
 o={k:next(x for x in objs if x['kind']=='post' and 0<sign*x['center'][1]<.22) for k,sign in [('left_base',1),('right_base',-1)]};goal=relative_goal(task()[2],o);slab=next(x for x in objs if x['kind']=='long');a=board_surface(dep,slab,slab['dims']);print('goal',goal, 'span',np.linalg.norm(np.subtract(*[x['center'] for x in o.values()])), 'board',a);out.append(dict(id=id,table=f,candidates=objs,goal=goal,surface=a,supports=o,patches=p))
(m/'base.json').write_text(json.dumps(out,indent=2,default=lambda a:a.tolist()),encoding='utf8')
