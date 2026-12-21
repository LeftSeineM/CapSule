"""Uses fake transport only, real archived JPEG frames and temporary files."""
from pathlib import Path
import json
import socket
import socketserver
import tempfile
import threading
import time
import unittest
from unittest.mock import Mock,patch
from types import SimpleNamespace as Obj
from sdk65_runtime import Fault,IndexMonitor,Runtime,Owner,locked,serve,request,exclusive_start
from sdk65_recording import SERIAL,CAMERAS
from test_sdk65_recording import Camera


class SessionRuntimeTest(unittest.TestCase):
    def setUp(self):
        d=tempfile.TemporaryDirectory()
        self.addCleanup(d.cleanup)
        self.root=Path(d.name)
        self.vendor=Mock()
        self.vendor.system.get_static_info.return_value.device_sn=SERIAL
        self.vendor.head_camera=Camera('head')
        self.vendor.left_arm_camera=Camera('left')
        self.vendor.right_arm_camera=Camera('right')
        self.gen=Mock(return_value='A')
        self.owner=Owner(self.vendor,self.root,self.gen,'A')
        self.rt=Runtime(self.root,owner=self.owner)
        self.session=self.owner.session
        names=[s+'_arm_joint'+str(i) for s in ('left','right') for i in range(1,7)]
        names+=['left_arm_gripper','right_arm_gripper','lift_joint']
        self.msg=Obj(name=names,position=[0.]*14+[.5])
        self.vendor.state.get_all_joint_states.return_value=self.msg

    def tearDown(self):
        if self.owner.take is not None and not self.owner.take.sealed:
            self.owner.take.finish()
        self.vendor.system.set_work_mode.assert_not_called()
        self.vendor.robot_control.set_manipulator_control_mode.assert_not_called()
        self.vendor.robot_control.homing.assert_not_called()
        self.vendor.left_arm.set_joint_positions.assert_not_called()
        self.vendor.right_arm.set_joint_positions.assert_not_called()
        self.vendor.close.assert_not_called()

    def ask(self,op,**fields):
        return self.rt.request(dict(op=op,session=self.session,**fields))

    def test_denied_rpc_methods(self):
        for name in ('set_work_mode','grip','home','segment','exec','shutdown','reboot','reset'):
            self.assertFalse(self.ask(name)['ok'])

    def test_preexisting_client(self):
        with patch('sdk65_runtime.socket.gethostname',return_value='CONFIGURE_DEVICE_HOST'), \
             patch('sdk65_runtime.subprocess.check_output',return_value='established'):
            with self.assertRaisesRegex(Fault,'existing vendor'):exclusive_start()

    def test_changed_host(self):
        with patch('sdk65_runtime.socket.gethostname',return_value='wrong'):
            with self.assertRaisesRegex(Fault,'host identity'):exclusive_start()

    def test_duplicate_start_and_foreign_stop(self):
        self.assertTrue(self.ask('start',take='take1')['ok'])
        self.assertFalse(self.ask('start',take='take2')['ok'])
        self.assertFalse(self.ask('finish',take='take2')['ok'])
        self.assertFalse(self.rt.request(dict(session='expired',op='finish',take='take1'))['ok'])
        self.assertTrue(self.owner.take.healthy())
        self.assertTrue(self.ask('finish',take='take1')['result']['complete'])
        self.assertTrue(self.ask('observe')['ok'])
        self.assertTrue(self.ask('start',take='take2')['ok'])
        self.assertTrue(self.ask('finish',take='take2')['ok'])
        self.assertFalse(self.ask('start',take='take1')['ok'])

    def test_active_binding_cannot_lose_recorder(self):
        self.assertTrue(self.ask('start',take='held')['ok'])
        self.owner.controller=Mock()
        self.assertFalse(self.ask('finish',take='held')['ok'])
        self.assertTrue(self.owner.take.healthy())
        self.owner.end_binding()
        self.assertTrue(self.ask('finish',take='held')['ok'])

    def test_disjoint_ids(self):
        for take in ('../x','.','a/b','x:' ,0,'',None):
            self.assertFalse(self.ask('start',take=take)['ok'])

    def test_read_failure_permanently_locks_old_session(self):
        self.vendor.state.get_all_joint_states.side_effect=TimeoutError('vendor stalled')
        self.assertFalse(self.ask('observe')['ok'])
        self.vendor.state.get_all_joint_states.side_effect=None
        self.assertFalse(self.ask('observe')['ok'])
        self.assertEqual(self.vendor.state.get_all_joint_states.call_count,1)

    def test_wrong_robot(self):
        self.vendor.system.get_static_info.return_value.device_sn="85"
        self.assertFalse(self.ask('observe')['ok'])
        self.vendor.state.get_all_joint_states.assert_not_called()

    def test_generation_change(self):
        self.owner.controller=Mock()
        controller=self.owner.controller
        self.gen.return_value='B'
        with self.assertRaises(Fault):self.owner.run_stage('segment',0)
        self.assertTrue(controller.failed)
        self.gen.return_value='A'
        self.assertFalse(self.ask('observe')['ok'])
        controller.segment.assert_not_called()

    def test_no_duplicate_joints(self):
        self.msg.name[-1]=self.msg.name[-2]
        self.assertFalse(self.ask('observe')['ok'])

    def test_nonfinite(self):
        self.msg.position[-1]=float('nan')
        self.assertFalse(self.ask('observe')['ok'])

    def test_write_uncertain(self):
        action=Mock()
        self.owner.controller=action
        action.segment.side_effect=TimeoutError('lost response')
        with self.assertRaises(TimeoutError):self.owner.run_stage('segment')
        with self.assertRaises(Fault):self.owner.run_stage('segment')
        action.segment.assert_called_once()

    def test_unset_mode_readable_without_activation(self):
        class Unset(Exception):
            def details(self):return 'Control mode is not set'
        self.vendor.robot_control.get_manipulator_control_mode.side_effect=Unset()
        self.assertEqual(self.ask('observe')['result']['sdk_reported_mode'],'UNSET')
        self.assertIsNone(self.owner.controller)

    def test_index_advance_and_regression(self):
        monitor=IndexMonitor(self.root)
        rt=Runtime(self.root,monitor=monitor)
        self.assertFalse(rt.request(dict(op='observe',session=rt.session))['ok'])
        raw=self.root/'sdk_camera_originals'
        raw.mkdir()
        def write(i):
            t=time.time_ns()
            for name in CAMERAS:
                (raw/(name+'_rgb_stream.pkl')).write_bytes(b'JPEG')
                row=dict(frame=i,wall=t/1e9,stamp=dict(sec=t//10**9,nanosec=t%10**9))
                with (raw/(name+'_rgb_stream_timestamps.jsonl')).open('a') as f:print(json.dumps(row),file=f)
        write(3)
        self.assertFalse(monitor.poll()['index_advancing'])
        time.sleep(.01)
        write(5)
        self.assertTrue(monitor.poll()['index_advancing'])
        write(4)
        self.assertIn('regression',monitor.poll()['fault'])
        write(6)
        self.assertFalse(monitor.poll()['index_advancing'])

    @unittest.skipUnless(hasattr(socketserver,'UnixStreamServer'),'Linux target')
    def test_real_local_socket_two_clients_one_owner(self):
        root=self.root/'sock'
        thread=threading.Thread(target=serve,args=(root,lambda:Runtime(root,monitor=IndexMonitor(self.root)),1),daemon=True)
        thread.start()
        for _ in range(100):
            if (root/'sdk.sock').is_socket():break
            time.sleep(.005)
        self.assertTrue((root/'sdk.sock').is_socket())
        with self.assertRaises(BlockingIOError):
            with locked(root):self.fail('took lock twice')
        a=request(root,dict(op='status'))
        b=request(root,dict(op='status'))
        self.assertTrue(a['ok'])
        self.assertEqual(a['result']['session'],b['result']['session'])
        self.assertFalse(request(root,dict(op='grip'))['ok'])
        thread.join(3)
        self.assertFalse(thread.is_alive())
        self.assertFalse((root/'sdk.sock').exists())


if __name__=='__main__':
    unittest.main()
