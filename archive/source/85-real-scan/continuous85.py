import subprocess,json,time
from pathlib import Path
p='run85-20261219-034502-'
stats=json.load(open(p+'stats.json'))
args=['ffmpeg','-nostdin','-v','error','-n']
for n in ['head','left','right']:
 f=Path(p+n+'.mjpg')
 while not f.exists() or f.stat().st_size<stats[n]['bytes']:time.sleep(1)
 assert f.stat().st_size==stats[n]['bytes']
 args+=['-threads','3','-f','mjpeg','-framerate',str(stats[n]['fps']),'-i',str(f)]
args+=['-filter_complex','[0:v]fps=30,setsar=1[h];[1:v]fps=30,scale=480:360,setsar=1[l];[2:v]fps=30,scale=480:360,setsar=1[r];[l][r]vstack[w];[h][w]hstack,format=yuv420p[out]','-map','[out]','-an','-movflags','+faststart']
dest=p+'continuous.mp4'
subprocess.run(args+['-c:v','h264_nvenc','-preset','p3','-cq','24','-b:v','0',dest],check=True)
subprocess.run(['ffprobe','-v','error','-show_entries','stream=width,height,duration,nb_frames','-of','json',dest],check=True)
