"""Offline replay, real encoder trace and candidate screening. No live commands."""
from tower27 import *
from replay24 import Recorded
import unittest
from unittest.mock import patch

class Check(unittest.TestCase):
    def setUp(self):
        self.rows=list(map(json.loads,(PRIOR/'station.jsonl').read_bytes().splitlines()))
        self.trial=Trial(Recorded(PRIOR,self.rows[-2]))
    def test_response(self):
        desc=[]
        for idx,row in enumerate(self.rows):
            if row['event']!='request' or row['command']['stage']!='down':continue
            q,t=map(pose,row['command']['path']);r=self.rows[idx+1]['reply'];assert r['outcome']=='settled'
            measured=pose(self.rows[idx+3]['state']['q']);resp=descent_response(q,t,measured)
            desc.append(dict(request=row['seq'],**resp))
        self.assertEqual([r['weak'] for r in desc],[[],[0],[0],[0]])
        print('real down trace',desc)
    def test_reassessment(self):
        tr=self.trial;tr.capture();tr.link=Recorded(PRIOR,self.rows[-1]);s,q,a,h=tr.capture()
        u=reassess_left(q,s,tr.arms,tr.gap_history,tr.floor);delta=1000*(points(u)-points(q))
        cl=tr.audit(q,u,s['grips'],s['grips']);self.assertTrue(np.allclose(delta,[[0,0,5],[0,0,0]],atol=.01));print('offline only',cl,delta)
        self.assertRaises(RuntimeError,reassess_left,q,dict(s,grips=[.45,.76]),tr.arms,tr.gap_history,tr.floor)
        self.assertRaises(RuntimeError,reassess_left,q,s,tr.arms,[[2,30],[3,30]],tr.floor)
    def test_sdk_syntax(self):compile((HERE/'bridge_sdk27.py').read_bytes(),'bridge_sdk27.py','exec')
if __name__=='__main__':unittest.main()
