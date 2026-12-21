from pathlib import Path
import subprocess,json,numpy as np
def export(p):
 cams=['head','left','right']
 rows={n:np.array([json.loads(l) for l in Path(p+n+'.jsonl').read_text().splitlines()]) for n in cams}
 fps=[(len(a)-1)/(a[-1,0]-a[0,0]) for a in rows.values()]
 args=['ffmpeg','-loglevel','error','-n']
 for n,f in zip(cams,fps):args+=['-f','mjpeg','-framerate',str(f),'-i',p+n+'.mjpg']
 args+=['-filter_complex','[0:v]scale=1280:720[h];[1:v]scale=480:360[l];[2:v]scale=480:360[r];[l][r]vstack[w];[h][w]hstack[out]','-map','[out]','-r','30','-c:v','libx264','-pix_fmt','yuv420p','-crf','18','-movflags','faststart',p+'views.mp4']
 if not Path(args[-1]).exists():subprocess.run(args,check=True)
 print(p,fps,[np.diff(i[:,0]).max() for i in rows.values()])
if __name__=='__main__':
 for i in Path().glob('tower85*-head.mjpg'):export(i.name[:-9])
