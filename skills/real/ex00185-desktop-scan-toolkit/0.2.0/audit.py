from pathlib import Path
from PIL import Image
import io,json,hashlib,numpy as np
out=Path(__file__).resolve().parent
src=out.parents[1]/'.tmp/probe85'
sha=lambda b:hashlib.sha256(b).hexdigest()
rows={}
for name in ['lower4','headok']:
 p=next(src.glob('probe85-'+name+'-*.json'))
 d=json.loads(p.read_bytes())
 assert d['identity']['device_sn']=='CONFIGURE_DEVICE_IDENTITY'
 (out/p.name).write_bytes(p.read_bytes())
 row=rows[name]=dict(source=p.name,pose=d.get('after',d.get('final_state')),frames={})
 for cam,info in d['final_frames'].items():
  f=next((src/name).glob('final_'+cam+'.*'))
  data=f.read_bytes()
  assert sha(data)==info['sha256']
  dest=out/(name+'_'+f.name);dest.write_bytes(data)
  im=Image.open(io.BytesIO(data[12:] if cam=='depth' else data)); im.load()
  row['frames'][cam]=dict(file=dest.name,size=im.size,sha256=sha(data))
  if cam=='depth':
   z=np.asarray(im);assert z.dtype==np.uint16
   row['nonzero']=float((z>0).mean())
 print(name,row['pose'],row['nonzero'],im.size)
(out/'history.json').write_text(json.dumps(rows,indent=2))
