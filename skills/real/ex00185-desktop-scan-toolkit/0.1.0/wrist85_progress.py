from pathlib import Path
import ast,hashlib,sys,json
sys.path.insert(0,'../../.tmp/cap_cv')
import cv2 as cv,numpy as np
a='run85-20261219-042109-';b='run85-20261219-042811-'
ns=dict(cv2=cv,np=np)
for node in ast.parse(Path('../Isaac_EX001搭塔/tower_signals.py').read_bytes()).body:
 if isinstance(node,ast.FunctionDef) and node.name=='fingers':exec(compile(ast.Module(body=[node],type_ignores=[]),'tower_signals','exec'),ns)
records=[];images=[]
for pre,poly in [(a+'13',[[244,186],[286,176],[303,247],[261,258]]),(b+'0',[[260,186],[302,176],[320,248],[277,258]]),(b+'2',[[279,188],[322,178],[339,250],[296,261]]),(b+'8',[[272,160],[333,147],[358,250],[295,265]])]:
 im=cv.imread(pre+'left.jpg');gray=cv.cvtColor(im,cv.COLOR_BGR2GRAY)
 x,y,row=ns['fingers'](gray);mid=(x+y)/2
 arr=np.array(poly,np.int32);cx,cy=arr.mean(0)
 records.append(dict(source=pre+'left.jpg',top_manual=poly,jaw_edges_px=[x,y],sample_row=row,center_offset_px=cx-mid))
 cv.polylines(im,[arr],True,(0,220,255),2);cv.line(im,(round(mid),105),(round(mid),350),(255,210,0),2)
 cv.circle(im,(round(cx),round(cy)),4,(0,220,255),-1)
 images.append(im[100:360,110:510])
print(records);cv.imwrite('wrist85_progress.jpg',np.vstack([np.hstack(images[:2]),np.hstack(images[2:])]))
Path('wrist85_progress.json').write_text(json.dumps(records,indent=2,default=float))
