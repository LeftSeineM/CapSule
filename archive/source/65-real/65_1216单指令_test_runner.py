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
if __name__=='__main__':unittest.main()
