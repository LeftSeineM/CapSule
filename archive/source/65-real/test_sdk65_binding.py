"""Exercise actual entry point with in-memory substitute transport, no SDK connection."""
import sys
from types import SimpleNamespace as Obj
from enum import Enum
from unittest.mock import Mock, patch
import sdk_checks  # Load numerical modules before the isolated vendor stub.
from pathlib import Path
import unittest

from post_home_recovery import RecoveryBlocked, SwitchPreconditions
from sdk65_recording import SERIAL


class Mode(Enum):
    MANIPULATOR_JOINT_POSITIONS=1


class BindingTest(unittest.TestCase):
    def setUp(self):
        fake=Obj(ManipulatorControlMode=Mode, ManipulatorControlModeParam=Obj,
                 GripperPosition=Obj, JointPositions=Obj)
        imports=patch.dict(sys.modules,{'x2robot':Obj(sdk=fake),'x2robot.sdk':fake})
        imports.start()
        self.addCleanup(imports.stop)
        import sdk65_post as entry
        self.entry=entry
        self.robot=Mock()
        self.robot.system.get_static_info.return_value.device_sn=SERIAL
        self.robot.lift.get_lift_position.return_value.position=.5
        self.take=Obj(client=self.robot, healthy=lambda:True, root=Path('.'))
        self.logs=Mock()
        self.owner=entry.bind_trial(self.robot,self.take,self.logs,[0.]*6)

    def tearDown(self):
        self.robot.left_arm.set_joint_positions.assert_not_called()
        self.robot.right_arm.set_joint_positions.assert_not_called()
        self.robot.left_gripper.set_position.assert_not_called()
        self.robot.robot_control.set_manipulator_control_mode.assert_not_called()
        self.robot.close.assert_not_called()

    def test_stale_session(self):
        with self.assertRaises(RuntimeError):
            self.entry.bind_trial(Mock(),self.take,self.logs,[0.]*6)

    def test_unconfirmed_queue(self):
        with self.assertRaisesRegex(RecoveryBlocked,'previous targets'):
            self.owner.resume_after_homing(SwitchPreconditions(SERIAL,True,True,True,True,False))

    def test_lost_recording(self):
        self.take.healthy=lambda:False
        with self.assertRaises(RuntimeError):
            self.entry.bind_trial(self.robot,self.take,self.logs,[0.]*6)

    def test_closed_take_prevents_transition(self):
        take=Obj(client=self.robot,healthy=Mock(return_value=True),root=Path('.'))
        owner=self.entry.bind_trial(self.robot,take,self.logs,[0.]*6)
        take.healthy.return_value=False
        with self.assertRaisesRegex(RecoveryBlocked,'recorder'):
            owner.resume_after_homing(SwitchPreconditions(SERIAL,True,True,True,True,True))

    def test_no_prechecked_switch(self):
        with self.assertRaises(RecoveryBlocked):
            self.owner.grip(.7,.6,.8)
        with self.assertRaises(RecoveryBlocked):
            self.owner.segment(None,None,0.,(0.,1.))
