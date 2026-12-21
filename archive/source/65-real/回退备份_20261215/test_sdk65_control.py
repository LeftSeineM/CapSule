"""Offline transport and dispatcher tests. No SDK client is created."""
import json
from pathlib import Path
from types import SimpleNamespace as Box
from tempfile import TemporaryDirectory
from unittest import TestCase,main
from unittest.mock import Mock,patch
import hashlib
import sys
import time

import sdk65_motion as motion
import sdk65_control as c
from sdk65_runtime import Fault, SERIAL, Owner


class Device:
    def __init__(self):
        self.calls=[]
        self.q=[0.,.12,-.12,0.,0.,0.]*2+[.01,.01,.5,0.,0.]

    def get_static_info(self,timeout=None):
        return Box(device_sn=SERIAL)

    def get_dynamic_info(self,timeout=None):
        return Box(to_dict=lambda:{"mock":True})

    def get_lift_position(self,timeout=None):
        return Box(position=self.q[14])

    def set_work_mode(self,msg,timeout=None):
        self.calls.append("work")
        return Box(is_success=True)

    def get_manipulator_control_mode(self,timeout=None):
        return Box(mode=1)

    def set_manipulator_control_mode(self,msg,timeout=None):
        self.calls.append("joint_mode")
        return Box(is_success=True)

    def homing(self,timeout=None):
        self.calls.append("home")
        self.q[:12]=[0.]*12
        return Box(is_success=True)

    def set_lift_position(self,msg,timeout=None):
        self.calls.append("lift")
        self.q[14]=msg.position
        return Box(is_success=True)

    def set_pose(self,msg,timeout=None):
        self.calls.append("head")
        self.q[15:]=[motion.math.radians(msg.pitch),motion.math.radians(msg.yaw)]
        return Box(is_success=True)

    def get_motor_status(self,timeout=None):
        raise TimeoutError("fixture timeout")

    def get_rgb_image(self,timeout=None):
        return self.image(b"\xff\xd8test\xff\xd9\0")

    def get_raw_image(self,timeout=None):return self.get_rgb_image()

    def get_depth_image(self,timeout=None):
        return self.image(b"\x89PNG\r\n\x1a\n"+bytes(16)+b"\x10\0")

    def image(self,data):
        t=time.time_ns()-10000000
        return Box(data=data,header=Box(frame_id="test",stamp=Box(sec=t//10**9,nanosec=t%10**9)))


class Arm:
    def __init__(self,d,i):
        self.d=d
        self.i=i

    def set_position(self,msg,timeout=None):
        self.d.calls.append("jaw"+str(self.i))
        self.d.q[12+self.i]=msg.position
        return Box(is_success=True)

    def set_joint_positions(self,msg,timeout=None):
        self.d.calls.append("arm"+str(self.i))
        self.d.q[self.i*6:self.i*6+6]=msg.positions
        return Box(is_success=True)


class TestControl(TestCase):
    def setUp(self):
        tmp=TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.root=Path(tmp.name)
        self.dev=Device()
        client=Box(system=self.dev,lift=self.dev,head=self.dev,head_camera=self.dev,
                   left_arm_camera=self.dev,right_arm_camera=self.dev,robot_control=self.dev)
        for i,k in enumerate(("left","right")):
            setattr(client,k+"_arm",Arm(self.dev,i))
            setattr(client,k+"_gripper",Arm(self.dev,i))
        self.owner=Owner(client,self.root,lambda:("boot",),("boot",))
        self.take=Box(root=self.root/"take",healthy=lambda:True)
        self.owner.take=self.take
        if sys.platform=="win32":
            # Mocks only in the local tests. On EX001 Linux the real permissions are exercised.
            for shim in [patch('sdk65_control._private_folder'),
                         patch('sdk65_motion.private_json',
                               side_effect=lambda d,k:json.loads((d/(k+'.json')).read_bytes()))]:
                shim.start()
                self.addCleanup(shim.stop)
        self.rt=c.Control(self.root,self.owner)
        stubs=Box(ManipulatorControlMode=Box(MANIPULATOR_JOINT_POSITIONS=1),
                  RobotWorkMode=Box(SDK=3), RobotModeParam=Box,ManipulatorControlModeParam=Box,
                  LiftPosition=Box,HeadPose=Box,GripperPosition=Box,JointPositions=Box)
        for m in [patch.dict(sys.modules,{"x2robot":Box(sdk=stubs),"x2robot.sdk":stubs}),
                  patch('sdk65_motion.state',side_effect=lambda *a:list(self.dev.q)),
                  patch('sdk65_motion.service_logs',return_value=[]),
                  patch('sdk65_motion.verify_joint_transition',return_value=Box(active={'lift_absolute_movej_controller'})),
                  patch('sdk65_motion.latest_transition',side_effect=lambda _: (11,time.time(),Box(active={"dual_arm_joint_trajectory_controller"})))]:
            m.start()
            self.addCleanup(m.stop)

    def ask(self,op,**kw):
        return self.rt.request(dict(op=op,session=self.owner.session,**kw))

    def make(self,key,cmd):
        now=time.time()
        p=dict(session=self.owner.session,generation=['boot'],serial=SERIAL,take='take',
               issued=now-1,expires=now+7,start=list(self.dev.q),command=cmd)
        checks={k:True for k in motion.REQUIRED|{'empty_jaws'}}
        info=dict(plan_sha256=motion.digest(p),wall=now,checks=checks)
        evidence=dict(**info,geometry="test",health="test",clearance="test",controller="test")
        proof=dict(**info,evidence_sha256=motion.digest(evidence))
        for folder,data in [('plans',p),('reviews',proof),('evidence',evidence)]:
            f=self.root/folder/(key+'.json')
            f.write_bytes(motion.canonical(data))
            f.chmod(0o600)
        return p

    def execute(self,key,cmd):
        self.make(key,cmd)
        check=self.ask('preflight',id=key)
        self.assertTrue(check["ok"],check)
        result=self.ask('run',id=key,sha256=check['result']['sha256'])
        self.assertTrue(result["ok"],result)
        end=time.monotonic()+4
        while self.rt.busy and time.monotonic()<end:time.sleep(.01)
        self.assertIsNone(self.rt.busy)
        return self.ask('result',id=key)['result']

    def test_all_manifest_entries(self):
        self.assertEqual(len(c.catalog()),141)
        self.assertEqual(len(c.MANIFEST['services']),25)
        self.assertEqual(c.route("head_camera.get_depth_image"),'read')
        self.assertEqual(c.route("robot_control.homing"),'reviewed_home')
        self.assertNotEqual(c.route("robot_control.recover_emergency_stop"),'read')

    def test_artifacts(self):
        receipt=self.ask("rgbd")
        self.assertTrue(receipt["ok"],receipt)
        for name in c.CAMERA:
            d=receipt['result'][name]
            self.assertEqual(hashlib.sha256(Path(d['path']).read_bytes()).hexdigest(),d['sha256'])
        self.assertEqual(self.dev.calls,[])

    def test_single_command_gate(self):
        row=self.execute("sdk1",dict(kind='sdk'))
        self.assertEqual(row['outcome'],'verified')
        self.assertFalse(self.ask('run',id='sdk1',sha256='0'*64)['ok'])
        self.assertEqual(self.dev.calls,['work'])

    def test_no_unreviewed_raw(self):
        for msg in (dict(op="home"),dict(op="read",method="robot_control.homing"),
                    dict(op="run",id="../x",sha256="bad"),dict(op="preflight",id="not_here"),
                    dict(op="read",method="system.__class__"),dict(op="set_work_mode")):
            self.assertFalse(self.ask(**msg)['ok'])
        self.assertFalse(self.rt.request(dict(op="rgbd",session="old"))['ok'])
        self.assertFalse(self.ask("release")["ok"])
        self.assertEqual(self.dev.calls,[])

    def test_no_unreviewed_replay(self):
        plan=self.make("test",dict(kind='sdk'))
        check=self.ask("preflight",id="test")
        self.assertTrue(check['ok'],check)
        plan['expires']=time.time()-2
        (self.root/'plans/test.json').write_bytes(motion.canonical(plan))
        self.assertFalse(self.ask("run",id="test",sha256=check['result']['sha256'])['ok'])
        self.assertEqual(self.dev.calls,[])

    def test_motion_chain(self):
        for k,command in [('work',dict(kind='sdk')),('home',dict(kind='home')),
                          ('mode',dict(kind='joint_mode')),('lift',dict(kind='lift',meters=.51)),
                          ('look',dict(kind='head',degrees=[1.,0.])),
                          ('grip',dict(kind='grip',side='both',radians=.30,accepted=[.26,.34]))]:
            row=self.execute(k,command)
            self.assertEqual(row["outcome"],"verified",row)
        self.assertEqual(self.dev.calls[:4],["work","home","joint_mode","lift"])
        self.assertEqual(set(self.dev.calls[-2:]),{"jaw0","jaw1"})

    def test_dual_action(self):
        self.rt.motion.work=True
        self.rt.motion.activation=(time.time(),Box(active={'lift_absolute_movej_controller'}))
        q=self.dev.q[:12]
        goal=q.copy()
        goal[0]+=.003
        row=self.execute("dual",dict(kind='trajectory',side="both",samples=[q,goal],
                                      period_s=.05,grip_ranges=[[-.01,.02],[-.01,.02]]))
        self.assertEqual(row['outcome'],'verified',row)
        self.assertEqual(sorted(self.dev.calls),['arm0','arm0','arm1','arm1'])

    def test_optional_timeout_not_healthy(self):
        self.assertFalse(self.ask('read',method='head.get_motor_status')['ok'])
        self.assertEqual(self.ask('catalog')['result']['observed']['head.get_motor_status']['last'],'error')
        self.assertTrue(self.ask('read',method='system.get_dynamic_info')['ok'])

    def test_no_motion_on_loss(self):
        self.make('a',dict(kind='sdk'))
        self.take.healthy=lambda:False
        self.assertFalse(self.ask('preflight',id='a')['ok'])
        self.assertEqual(self.dev.calls,[])

    def test_unsafe_vector(self):
        for p in ([0.]*12,[0.]*6,[float('nan')]*12):
            with self.assertRaises(Fault):
                motion.check_shape(dict(kind="trajectory",samples=[p,p],period_s=.035,side="both",grip_ranges=[[0,.5],[0,.5]]))

    def test_soft_stop_latches(self):
        self.assertTrue(self.ask("stop")["ok"])
        self.assertFalse(self.ask("start",take="x")['ok'])
        self.assertEqual(self.dev.calls,[])


if __name__=="__main__":main()
