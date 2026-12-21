from pathlib import Path
import os,sys
out=Path('成果展示/桌面主动扫描-85号').resolve()
id=sys.argv[1]
for fn in ['pull85.py','stats85.py','continuous85.py']:
 if fn=='stats85.py':os.chdir(out)
 exec(compile((out/fn).read_text(encoding='utf-8-sig').replace('run85-20261219-034502',id),str(out/fn),'exec'),{'__file__':str(out/fn)})
