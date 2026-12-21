"""Camera replay plus explicitly synthetic post-recovery feedback. No SDK or live link."""
import unittest
from unittest.mock import patch
import tower26 as mod
from tower26 import *
from replay24 import Recorded

class EndOfReplay(Exception):pass

class Tape:
    session='offline-only'
    def __init__(self):
        rows=list(map(json.loads,(PRIOR/'station.jsonl').read_bytes().splitlines()))
        self.rows=iter(rows[-3:]);self.events=[];self.commands=[]
    def note(self,event,**kw):self.events.append((event,kw))
    def observe(self):return Recorded(PRIOR,next(self.rows)).observe()
    def execute(self,command):
        self.commands.append(command)
        if command['stage']=='down':raise EndOfReplay
        return dict(outcome='settled',session=self.session,id='mock')

class LoopTest(unittest.TestCase):
    def setUp(self):
        self.link=Tape();self.t=Trial(self.link)
        sleep=patch.object(mod.time,'sleep');sleep.start();self.addCleanup(sleep.stop)
    def test_last_three_real_frames(self):
        with self.assertRaises(StopIteration):self.t.approach()
        self.assertEqual([x['stage'] for x in self.link.commands],['servo'])
        self.assertEqual([k['action'] for e,k in self.link.events if e=='decision'],['recover'])
    def test_recover_then_resume(self):
        original=self.t.measure
        def fake(approach):
            if not self.link.commands:return original(approach)
            q=np.array(self.link.commands[-1]['path'][-1]);s=dict(self.link.checked_start,q=q.ravel().tolist())
            a=[dict(gap=18.,dx=.001,metric=.001,projected=.001,edges=[.001,.001],px=9.,scale=2.) for _ in range(2)]
            self.t.gap_history.append([18.,18.,.773,9.,9.]);return s,q,a,np.zeros(3)
        self.t.measure=fake
        with self.assertRaises(EndOfReplay):self.t.approach()
        self.assertEqual([x['stage'] for x in self.link.commands],['servo','down'])
        self.assertEqual([k['action'] for e,k in self.link.events if e=='decision'],['recover','down'])
    def test_transient_visual_loss(self):
        marker=object()
        with patch.object(self.t,'measure',side_effect=[ObserveAgain('unseen')]*5+[marker]):self.assertIs(self.t.capture(),marker)
        self.assertEqual(len(self.link.commands),0)
    def test_fault_propagates(self):
        with patch.object(self.t,'measure',side_effect=RuntimeError('health veto')) as f:
            with self.assertRaisesRegex(RuntimeError,'health veto'):self.t.capture()
            self.assertEqual(f.call_count,1)
    def test_unresolved_write_never_replayed(self):
        with patch.object(self.link,'execute',side_effect=TimeoutError('unknown receipt')) as f:
            with self.assertRaises(TimeoutError):self.t.approach()
            self.assertEqual(f.call_count,1)
    def test_gap_inside_loop(self):
        s,q,a,h=self.t.capture();self.t.gap_history.clear()
        for _ in range(2):
            self.t.gap_history.append([3.,30.,.773,24.,8.])
            with self.assertRaises(ObserveAgain):self.t.decide(s,q,a)
        self.t.gap_history.append([4.,31.,.773,23.,7.]);self.assertEqual(self.t.decide(s,q,a)[0],'recover')
        self.t.gap_history.append([4.,31.,.773,-23.,7.]);self.assertRaises(ObserveAgain,self.t.decide,s,q,a)
    def test_long_observation(self):
        o=self.link.observe();o['recording']=dict(healthy=True,started=o['frames']['head']['stamp_s']-120.)
        with patch.object(self.link,'observe',return_value=o):self.t.capture()
        self.assertFalse(self.link.commands)
    def test_recording_loss(self):
        o=self.link.observe();o['recording']=dict(healthy=False)
        with patch.object(self.link,'observe',return_value=o):
            with self.assertRaisesRegex(RuntimeError,'recording unavailable'):self.t.capture()
        self.assertFalse(self.link.commands)
    def test_storage_reserve(self):
        import film26
        from types import SimpleNamespace
        with patch.object(film26.shutil,'disk_usage',return_value=SimpleNamespace(free=1536*1024**2)):
            film26.check_space(HERE,1)
            with self.assertRaisesRegex(RuntimeError,'recording space'):film26.check_space(HERE,2)
    def test_sdk_bundle_syntax(self):
        for file in ('bridge_sdk26.py','monitor26.py','film26.py'):
            compile((HERE/file).read_bytes(),file,'exec')
        self.assertFalse(self.link.commands)
    def test_stale(self):
        row=next(self.link.rows);self.link.rows=iter([row,row]);self.t.capture()
        with self.assertRaisesRegex(RuntimeError,'repeated frame'):self.t.capture()
    def test_low_tip(self):
        s,q,a,h=self.t.capture()
        with self.assertRaisesRegex(RuntimeError,'too low'):restore_gap(q,a,self.t.arms,s['grips'],self.t.floor,.780)
if __name__=='__main__':unittest.main()
