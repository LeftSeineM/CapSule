"""Compose four synchronized original views, with audited mutually exclusive counts."""
import json
import subprocess
import sys
from pathlib import Path
import numpy as np
from audit_desktop85 import classify_particles

ROOT=Path(__file__).resolve().parent
sys.path.insert(0,str(ROOT.parents[1]/'.tmp/cap_cv'))
import cv2

def counts(points,pose):
    bottle,bowl=classify_particles(points,pose)
    return int(bottle.sum()),int(bowl.sum()),int((~bottle&~bowl).sum())

def compose(number):
    prefix=f'round{number}-';views=['head','overview','left','right']
    trace=[json.loads(s) for s in (ROOT/(prefix+'trace.jsonl')).read_text(encoding='utf-8').splitlines()]
    positions=np.load(ROOT/(prefix+'particle_states.npz'))['positions']
    caps=[cv2.VideoCapture(str(ROOT/(prefix+view+'.mp4'))) for view in views]
    assert all(cap.isOpened() for cap in caps)
    output=ROOT/(prefix+'四视角.mp4')
    proc=subprocess.Popen(['ffmpeg','-v','error','-y','-f','rawvideo','-pix_fmt','bgr24','-s','1280x1000','-r','10','-i','-','-c:v','libx264','-pix_fmt','yuv420p','-movflags','+faststart',str(output)],stdin=subprocess.PIPE)
    try:
        for i,row in enumerate(trace):
            tiles=[]
            for view,cap in zip(views,caps):
                ok,im=cap.read();assert ok,(i,view)
                # Suppress the original 27 px overlay before adding audited values.
                im=im[28:];h,w=im.shape[:2];scale=min(640/w,480/h);nw,nh=round(w*scale),round(h*scale)
                tile=np.zeros((480,640,3),np.uint8);x=(640-nw)//2;y=(480-nh)//2;tile[y:y+nh,x:x+nw]=cv2.resize(im,(nw,nh));cv2.putText(tile,view.upper(),(12,25),cv2.FONT_HERSHEY_SIMPLEX,.65,(255,255,255),2,cv2.LINE_AA);tiles.append(tile)
            a,b,c=counts(positions[i],np.array(row['bottle']))
            panel=np.zeros((40,1280,3),np.uint8);cv2.putText(panel,f'85 | Round {number} | {row["time_s"]:05.2f}s | {row["phase"]} | In bottle {a}  In bowl {b}  Elsewhere {c}',(15,28),cv2.FONT_HERSHEY_SIMPLEX,.65,(240,240,240),1,cv2.LINE_AA)
            proc.stdin.write(np.vstack((panel,np.hstack(tiles[:2]),np.hstack(tiles[2:]))).tobytes())
    finally:
        for cap in caps:cap.release()
        proc.stdin.close()
    assert proc.wait()==0

if __name__=='__main__':
    for n in map(int,sys.argv[1:]):compose(n)
