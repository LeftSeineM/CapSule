import unittest,base64
from runner import *

class Replay:
    def __init__(self):
        self.dir=m/'post-runs/board-down22'
        self.row=json.loads((self.dir/'station.jsonl').read_bytes().splitlines()[-1])
    def observe(self):
        r=self.row
        return dict(seq=r['seq'],state=r['state'],frames={k:dict(meta,base64=base64.b64encode((self.dir/meta['file']).read_bytes())) for k,meta in r['meta'].items()})
    def note(self,*args,**kwargs):pass
    def execute(self,cmd):raise AssertionError('no writes during replay')

class Tests(unittest.TestCase):
    def test_first_and_stale(self):
        t=Trial(Replay());s,q,a,h=t.capture();print(t.offset)
        self.assertEqual(suggest(q,a,t.floor)[0],'servo')
        with self.assertRaisesRegex(RuntimeError,'repeated'):t.capture()
    def test_mesh_and_stages(self):
        t=Trial(Replay());s,q,a,h=t.capture();w=s['grips']
        for n in range(14):
            stage,u=suggest(q,a,t.floor);print(stage,points(u)[:,2]-t.floor)
            if stage=='close':break
            t.audit(q,u,w,w);q=u
            for item,x in zip(a,points(u)[:,0]):item.update(px=(.575-x)/.00023,dx=.575-x)
        self.assertEqual(stage,'close');print(t.audit(q,q,w,[.42]*2,True))
        for i,v in enumerate(q):print('pad',[(f[:,2].min()-t.floor)*1000 for f in finger_bands(t.arms[i],v,.48)])
        with self.assertRaises(RuntimeError):t.audit(q,q+1,w,w)
    def test_changed(self):
        t=Trial(Replay());t.link.row['state']['q'][0]+=.05
        with self.assertRaisesRegex(RuntimeError,'start changed'):t.capture()
    def test_sdk_syntax(self):
        compile((HERE/'board_sdk.py').read_bytes(),'board_sdk.py','exec')
    def test_observed_trial(self):
        p=m/'post-runs'/JOB
        rows=[json.loads(x) for x in (p/'station.jsonl').read_bytes().splitlines()]
        count=0;target=None
        for row in rows:
            if row['event']=='request':prev,target=map(pose,row['command']['path'])
            if row['event']=='frames' and target is not None:
                actual=pose(row['state']['q']);followed(prev,target,actual);count+=1;target=None
        self.assertEqual(count,6)
        s=rows[-1]['state'];frames={k:(p/v['file']).read_bytes() for k,v in rows[-1]['meta'].items()}
        _,_,b=surface(decode_depth(frames['depth']),load(m/'bridge_paths.json')['scene']['long'])
        a=wrists(frames,s,b['center'][2]);stage,t=suggest(actual,a,.7549)
        self.assertEqual(stage,'servo');delta=points(t)-points(actual)
        print('replay only, candidate mm',delta*1000)
        self.assertLess(abs(delta[0,0]),.0001);self.assertLess(delta[1,0],-.001)
    def test_stall(self):
        q=pose(Replay().row['state']['q']);t=q.copy();t[1,2]+=.006
        with self.assertRaises(RuntimeError):followed(q,t,q)
if __name__=='__main__':unittest.main()
