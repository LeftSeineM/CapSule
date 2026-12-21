"""Client-only regression tests; no SDK connection or motion calls."""
from pathlib import Path
from tempfile import TemporaryDirectory
import time,json,hashlib
from unittest import TestCase,main
from unittest.mock import patch
from sdk65_sol_adaptive import AdaptiveSolClient,SolClient,Fault,ORDER,ordered_state,CAMERAS

class Review(TestCase):
    def setUp(self):
        tmp=TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        c=AdaptiveSolClient.__new__(AdaptiveSolClient)
        self.c=c
        c.root=Path(tmp.name)
        d=c.root/'captures'
        d.mkdir()
        f=d/'offline'
        f.write_bytes(b'fixture')
        self.frame=dict(stamp=time.time()-.03,path=str(f),bytes=7,sha256=hashlib.sha256(b'fixture').hexdigest())
        self.frames={name:dict(self.frame) for name in CAMERAS}
        c.status=lambda:dict(active_request=None,motion_locked=False,state=dict(recording='r',stage_bound=False))
        self.q=[0.,.0021,-.019,0.,0.,0.]*2+[0.,0.,.78,0.,0.]
        c.read=lambda method:{'data':dict(name=list(ORDER),position=self.q)}
        block=patch.object(SolClient,'run',side_effect=AssertionError('no write permitted'))
        self.mock=block.start()
        self.addCleanup(block.stop)

    def test_sync_recovers(self):
        with patch.object(SolClient,'rgbd',side_effect=[Fault('unsynchronized RGB-D'),self.frames]) as read:
            self.assertLess(self.c.rgbd()['skew_s'],.10)
            self.assertEqual(read.call_count,2)

    def test_replace_only_old_frame(self):
        with patch.object(SolClient,'rgbd',side_effect=Fault('unsynchronized RGB-D')):
            sequence=[dict(self.frame,stamp=time.time()-.21),self.frame,self.frame,self.frame,self.frame]
            self.c.read=lambda name:sequence.pop(0)
            r=self.c.rgbd()
            self.assertEqual(r['acquisition'][-1],'refresh depth')
            self.assertLess(r['oldest_age_s'],.30)

    def test_fixed_old_frame_is_rejected(self):
        with patch.object(SolClient,'rgbd',side_effect=Fault('old camera frame')):
            self.c.read=lambda name:dict(self.frame,stamp=self.frame['stamp']-2)
            with self.assertRaisesRegex(Fault,'advance'):self.c.rgbd()

    def test_transport_not_retried(self):
        with patch.object(SolClient,'rgbd',side_effect=Fault('generation changed')) as read:
            with self.assertRaises(Fault):self.c.rgbd()
            read.assert_called_once()

    def test_hash_mismatch(self):
        self.frames['left']['bytes']=999
        with patch.object(SolClient,'rgbd',return_value=self.frames):
            with self.assertRaisesRegex(Fault,'mismatch'):self.c.rgbd()

    def test_17_from_real_reply(self):
        raw=Path(__file__).with_name('65_control_live_smoke.jsonl')
        r=next(j for j in (json.loads(l) for l in raw.read_bytes().splitlines() if l.strip())
               if j.get('name')=='state.get_all_joint_states')
        q=ordered_state(r['result']['data'])
        self.assertEqual(len(q),17)
        self.assertAlmostEqual(q[14],.78,places=4)
        with self.assertRaises(Fault):ordered_state(dict(name=ORDER[:15],position=q[:15]))

    def test_per_stage_scope(self):
        self.q[3]=.098
        self.assertEqual(self.c.diagnose({'kind':'home'})['issues'],[])
        self.assertFalse(self.c.diagnose({'kind':'home'})['reviewed'])
        self.assertEqual(self.c.diagnose({'kind':'lift','meters':.50})['issues'][0]['category'],
                         'home_required_before_lift')
        self.q[3]=.005
        self.assertEqual(self.c.diagnose({'kind':'lift','meters':.50})['issues'],[])
        self.assertEqual(self.c.diagnose({'kind':'trajectory','side':'left'})['issues'][0]['category'],
                         'no_feasible_first_sample')

    def test_negative_review_is_never_overridden_by_quality(self):
        with patch.object(SolClient,'prepare',side_effect=Fault('unknown clearance')):
            with self.assertRaisesRegex(Fault,'unknown clearance'):
                self.c.prepare_stage({'kind':'home'},review=None,quality={'pose':1.0})
        self.mock.assert_not_called()

    def test_skip_image_requests_for_conflicting_start(self):
        with patch.object(SolClient,'rgbd',return_value=self.frames) as snapshot:
            blocked=self.c.trajectory_scene('left')
            self.assertEqual(blocked['conflicts'],['left_arm_joint2','left_arm_joint3'])
            self.assertIsNone(blocked['frames'])
            snapshot.assert_not_called()
            self.q[1:3]=[.1,-.1]
            self.assertEqual(self.c.trajectory_scene('left')['frames']['acquisition'],['group'])
            snapshot.assert_called_once()
        self.mock.assert_not_called()

if __name__=='__main__':main()
