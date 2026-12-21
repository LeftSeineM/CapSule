"""Run the Sol client against the local simulated SDK dispatcher with no network."""
from unittest import TestCase,main
from unittest.mock import patch
import json
import time
import sdk65_sol_client
import sdk65_motion as motion
from sdk65_runtime import Fault
import test_sdk65_control as transport


class Contract(TestCase):
    def setUp(self):
        self.stub=transport.TestControl()
        self.stub.setUp()
        self.addCleanup(self.stub.doCleanups)
        mock=patch.object(sdk65_sol_client,"request",side_effect=lambda root,msg:self.stub.rt.request(msg))
        mock.start()
        self.addCleanup(mock.stop)
        self.client=sdk65_sol_client.SolClient(self.stub.root)

    def test_read_and_recording(self):
        self.assertIn('system.get_dynamic_info',self.client.catalog()['methods'])
        self.assertTrue(self.client.read('system.get_dynamic_info')['data']['mock'])
        self.assertIn('depth',self.client.rgbd())
        with self.assertRaises(Fault):
            self.client.read("robot_control.homing")
        self.assertFalse(self.stub.dev.calls)

    def test_denied_without_independent_review(self):
        with self.assertRaises(Fault):
            self.client.prepare(dict(kind="home"),source_positions=self.stub.dev.q,
                                review=lambda p:{"plan_sha256":"not-reviewed"})
        self.assertEqual(self.stub.dev.calls,[])

    def test_reuse_server_receipt_no_second_dispatch(self):
        self.stub.make("trial",dict(kind="sdk"))
        receipt=self.client.preflight("trial")
        self.client.run(receipt)
        final=self.client.wait(receipt["id"])
        self.assertEqual(final['outcome'],'verified')
        with self.assertRaises(Fault):
            self.client.run(receipt)
        self.assertEqual(self.stub.dev.calls,['work'])

    def test_early_release_denied_while_recording(self):
        with self.assertRaises(Fault):self.client.release_unarmed()
        self.assertFalse(self.stub.rt.release_requested)


if __name__=='__main__':main()
