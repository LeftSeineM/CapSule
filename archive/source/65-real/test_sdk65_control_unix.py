import json
from pathlib import Path
from tempfile import TemporaryDirectory
from threading import Thread
import time
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch

import sdk65_control as control
from sdk65_runtime import Fault, Owner, request
from test_sdk65_control import Device


class ControlSocketTest(unittest.TestCase):
    def test_real_control_catalog_and_lock(self):
        with TemporaryDirectory() as directory:
            root = Path(directory)
            device = Device()
            fake = Owner(SimpleNamespace(system=device, head=device), root, lambda: ('fixture',), ('fixture',))
            first = Mock(return_value=fake)
            second = Mock(side_effect=AssertionError('second owner factory was reached'))
            instances = []
            failed = []
            production = control.Control

            def instrument(*args):
                instance = production(*args)
                instances.append(instance)
                return instance

            def run_server():
                try:
                    control.serve_control(root, first)
                except Exception as error:
                    failed.append(error)

            with patch.object(control, 'Control', side_effect=instrument):
                thread = Thread(target=run_server, daemon=True)
                thread.start()
                try:
                    until = time.monotonic()+3
                    while not instances and not failed and time.monotonic() < until:
                        time.sleep(.01)
                    self.assertTrue(instances, failed)
                    status = request(root, {'op':'status'})
                    session = status['result']['session']
                    catalog = request(root, {'op':'catalog','session':session})
                    self.assertTrue(catalog['ok'], catalog)
                    self.assertTrue(catalog['result']['methods'])
                    size = len((json.dumps(catalog,allow_nan=False)+'\n').encode())
                    self.assertLess(size,65536)
                    print('real control Handler catalog reply bytes',size,flush=True)
                    with self.assertRaises(BlockingIOError):
                        control.serve_control(root, second)
                    second.assert_not_called()
                    first.assert_called_once()
                    self.assertFalse(request(root, {'op':'result','session':session,'id':'missing-fixture'})['ok'])
                finally:
                    if instances:
                        instances[0].release_requested = True  # Fake fixture cleanup only.
                    thread.join(3)
                self.assertFalse(thread.is_alive())
                self.assertFalse(failed)
                self.assertFalse((root/'sdk.sock').exists())


class ControlExclusiveTest(unittest.TestCase):
    def test_preexisting_sdk_socket_excludes_new_client(self):
        with patch('sdk65_runtime.socket.gethostname', return_value='CONFIGURE_DEVICE_HOST'), \
             patch('sdk65_runtime.subprocess.check_output', return_value='existing SDK peer'), \
             patch('sdk65_runtime.service_generation') as read_generation:
            with self.assertRaisesRegex(Fault, 'existing vendor connections'):
                control.exclusive_start()
            read_generation.assert_not_called()
