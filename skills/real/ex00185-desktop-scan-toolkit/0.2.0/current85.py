from pathlib import Path
exec(Path('depth_guard85.py').read_text().split(' for n,l,t,r,b')[0]+' return xyz,x,y,ok,im\n')
run='check-20261219-043615-'
j=json.loads(next(l[6:] for l in open(run+'sdk.txt') if l.startswith('AFTER ')))['joints']
q.update(j);grip(j['left_arm_gripper'])
s=np.array([j[k] for k in names])
xyz,x,y,ok,im=examine('')
co=xyz[:,2]*1000
def roi(l,t,r,b,dark=False):
 sel=ok&(x>=l)&(x<r)&(y>=t)&(y<b)
 if dark:sel[sel]=im[y[sel],x[sel]].max(1)<85
 return sel
def measure(sel):
 a=co[sel];return [len(a),np.percentile(a,[5,25,50,75,95]).round(1).tolist() if len(a) else None]
if __name__=='__main__':
 print('actual',tcp(s)[0],np.array([bounds(k) for k in tips]))
 regions=dict(cable=roi(139,392,211,414,True),outer=roi(218,383,253,411,True),inner=roi(329,378,357,400),top=roi(313,399,340,411),table=roi(365,385,420,463))
 report={k:measure(v) for k,v in regions.items()};print(report)
 report['tips_low_m']=[float(bounds(k)[0,2]) for k in tips]
 Path('clearance_043615.json').write_text(json.dumps(report,indent=2))
 for v0 in range(325,426,10):
  print(v0,' '.join(str(int(np.median(co[a]))) if (a:=roi(u,v0,u+10,v0+10)).sum()>1 else '---' for u in range(130,361,10)))
 for k in tips:
  print(k)
  f=fk(k.replace('_link','_tip_link'))[:3,3]
  for key in ['driver','description']:
   c=np.array(D[key]['color']);p=(f-c[:3,3])@c[:3,:3]
   print(key,cv.projectPoints(p[None],np.zeros(3),np.zeros(3),K('color'),np.array(I['color']['d']))[0].flatten())
