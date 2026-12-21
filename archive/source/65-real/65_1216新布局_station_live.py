from link import *
from paths import *
from tower_cycle import startup,TowerCycle
from tower_signals import depth_patches
from align_vision import image_measure
from collections import deque
import traceback

def raw(obs):return {k:base64.b64decode(v['base64'],validate=True) for k,v in obs['frames'].items()}
def dump(x):return json.dumps(x,default=lambda x:x.tolist(),allow_nan=False,ensure_ascii=False)
def need(v,why):
 if not v:raise RuntimeError(why)
def initial(link):
 o=link.observe();st=link.status();ctx=startup(st,o,raw(o),archive=False)
 link.note('scene',ctx=ctx)
 print(ctx['state']['q'],ctx['state']['grips'],[(x['kind'],np.round(x['center'],3).tolist()) for x in ctx['candidates']],flush=True)
 return ctx,o
if __name__=='__main__':
 l=Link(sys.argv[1],'left')
 try:
  l.start();first,o=initial(l);second,o=initial(l);print(l.status()['temps']);print('mode stable, observations',first['scene_id'],second['scene_id'])
 finally:
  if hasattr(l,'session'):l.finish()
