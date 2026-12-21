"""Purely offline protocol checks using fake SDK functions. No device access."""
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace as Box
from unittest.mock import Mock
from datetime import datetime,timezone
import json
import time
import unittest
from post_home_recovery import RecoveryBlocked, StationarySample, SwitchPreconditions
from sdk65_empty_trial import run_once,check_path,SERIAL

class Workflow(unittest.TestCase):
    def setUp(self):
        tmp=TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.owner=Mock(session='offline',controller=None)
        self.owner.take=Box(root=Path(tmp.name),healthy=lambda:True)
        self.site=Mock()
        self.site.verify.return_value=SwitchPreconditions(SERIAL,True,True,True,True,True)
        self.pose=(0.,.036,-.036,0.,0.,0.)*2
        self.target=(.05,*self.pose[1:])
        def stationary(client):
            time.sleep(.003)
            return StationarySample(time.time(),self.pose,.50)
        self.site.read_stationary.side_effect=stationary
        self.site.reviewed_target.return_value=self.target
        self.owner.bind_after_home.side_effect=lambda *a:stationary(None)
        def move(key,start,goal,*args):
            self.pose=tuple(goal[0]+goal[1])
        self.owner.run_stage.side_effect=move
        self.lines=[]
        def homing(timeout):
            time.sleep(.002)
            stamp=datetime.fromtimestamp(time.time(),timezone.utc).isoformat()
            self.lines.extend([stamp+' OnSwitchControllerMode, target_mode: 11',
                        stamp+' [evaluate_switch_result] Deactivated controllers: [ left_arm_joint_controller right_arm_joint_controller ]',
                        stamp+' [evaluate_switch_result] Activated controllers: [ dual_arm_joint_trajectory_controller ]'])
            time.sleep(.002)
            return Box(is_success=True)
        self.owner.client.robot_control.homing.side_effect=homing

    def test_protected_return_with_substitutes(self):
        self.assertTrue(run_once(self.owner,self.site,lambda:self.lines)['endpoints_consistent'])
        self.assertEqual(self.owner.run_stage.call_count,2)
        self.owner.end_binding.assert_called_once()
        self.owner.client.close.assert_not_called()
        with self.assertRaises(FileExistsError):run_once(self.owner,self.site,lambda:self.lines)
        self.owner.client.robot_control.homing.assert_called_once()

    def test_unverified_queue_no_homing(self):
        self.site.verify.return_value=SwitchPreconditions(SERIAL,True,True,True,True,False)
        with self.assertRaises(RecoveryBlocked):run_once(self.owner,self.site,lambda:self.lines)
        self.owner.client.robot_control.homing.assert_not_called()
        self.owner.run_stage.assert_not_called()

    def test_stale_activation_cannot_send(self):
        with self.assertRaises(RecoveryBlocked):run_once(self.owner,self.site,lambda:[])
        self.owner.bind_after_home.assert_not_called()
        self.owner.run_stage.assert_not_called()

    def test_prior_endpoints_blocked(self):
        old=json.loads(Path(__file__).with_name('65_previous_empty_probe.json').read_bytes())
        with self.assertRaisesRegex(RecoveryBlocked,'margin'):
            check_path(sum(old['start'],[]),sum(old['target'],[]))

    def test_no_follow_no_return(self):
        self.owner.run_stage.side_effect=None
        with self.assertRaisesRegex(RecoveryBlocked,'did not follow'):
            run_once(self.owner,self.site,lambda:self.lines)
        self.owner.run_stage.assert_called_once()
        self.owner.invalidate.assert_called_once()
        self.owner.client.close.assert_not_called()

    def test_no_blind_retry(self):
        self.owner.client.robot_control.homing.side_effect=TimeoutError('no receipt')
        with self.assertRaises(TimeoutError):run_once(self.owner,self.site,lambda:self.lines)
        self.owner.client.robot_control.homing.assert_called_once()
        self.owner.run_stage.assert_not_called()

    def test_first_sample_out_of_home_range(self):
        self.pose=(.05,*self.pose[1:])
        with self.assertRaisesRegex(RecoveryBlocked,'home posture'):
            run_once(self.owner,self.site,lambda:self.lines)
        self.owner.client.robot_control.homing.assert_not_called()
