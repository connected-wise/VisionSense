# SPDX-License-Identifier: Apache-2.0
"""rk1_hw/power_node behind the host service rk1-powerd of software/linux, as on the kit. The board is simulated, and the system
calls of the service (power mode, power off) are replaced."""
import atexit
import configparser
import importlib.machinery
import importlib.util
import os
import shutil
import sys
import tempfile
import threading
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
from rclpy.qos import DurabilityPolicy, QoSProfile
from rk1_msgs.msg import BoardStatus, PowerRails, PowerState, ShutdownRequest
from rk1_msgs.srv import SetOutput

from rk1_hw_sim import rk_proto as p
from rk1_hw_sim.boards import PowerBoard
from rk1_hw_sim.testing import Probe

DIR = tempfile.mkdtemp(prefix='rk1_service_')
atexit.register(shutil.rmtree, DIR, True)
KEEP = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
HOST = os.path.join(os.path.dirname(os.path.realpath(__file__)), '..', '..', '..', 'linux', 'host', 'root')
SERVICE = os.path.join(HOST, 'usr', 'lib', 'rk1', 'rk1-powerd')


def load_service():
    sys.modules['rk_proto'] = p         # on the kit the generated module lies beside the program
    loader = importlib.machinery.SourceFileLoader('rk1_powerd', SERVICE)
    module = importlib.util.module_from_spec(importlib.util.spec_from_loader('rk1_powerd', loader))
    sys.dont_write_bytecode = True
    loader.exec_module(module)
    return module


class System:
    """Stands for the operating system. Nothing here switches off the test machine."""

    def __init__(self):
        self.offs, self.set_modes = [], []

    def module(self):
        return p.ModuleType.T4000

    def temperature(self):
        return 51.25

    def power(self):
        return 43.2

    def started(self):
        return True

    def stopping_for_good(self):
        return False

    def power_off(self):
        self.offs.append(time.monotonic())

    def modes(self):
        return [(40, 2), (70, 1)]

    def set_mode(self, mode):
        self.set_modes.append(mode)
        return True

    def mode(self):
        return self.set_modes[-1] if self.set_modes else 1

    def drive_temperature(self):
        return 45.0

    def report(self, rule, limit, power):
        pass

    def recording(self, on):
        self.records = on


def generate_test_description():
    node = launch_ros.actions.Node(
        package='rk1_hw', executable='power_node', output='screen',
        parameters=[{'device': f'{DIR}/rk_pwr', 'thermal_root': f'{DIR}/none', 'silence_timeout': 1.0, 'reopen_after': 1.5,
                     'shutdown_grace': 2.0, 'poweroff_command': ['touch', f'{DIR}/off']}])
    return launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()]), {'node': node}


@unittest.skipUnless(os.path.isfile(SERVICE), 'software/linux is not here')
class TestPowerService(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.board = PowerBoard(f'{DIR}/rk_pwr_uart')
        cls.board.start_thread()
        cls.system = System()
        cls.start_service()
        cls.probe = q = Probe()
        q.listen(PowerState, '/rk1/power/state', KEEP)
        q.listen(PowerRails, '/rk1/power/rails')
        q.listen(BoardStatus, '/rk1/power/board')
        q.listen(ShutdownRequest, '/rk1/power/shutdown_request', KEEP)
        assert q.wait(lambda: q.last('/rk1/power/board'), 10), 'no data from the node'

    @classmethod
    def start_service(cls):
        conf = configparser.ConfigParser()
        conf.read(os.path.join(HOST, 'etc', 'rk1', 'host.conf'))
        conf['power'].update({'device': f'{DIR}/rk_pwr_uart', 'link': f'{DIR}/rk_pwr'})
        cls.service = load_service().Daemon(conf['power'], cls.system)
        cls.thread = threading.Thread(target=cls.service.run, daemon=True)
        cls.thread.start()

    @classmethod
    def stop_service(cls):
        cls.service.running = False
        cls.thread.join()

    @classmethod
    def tearDownClass(cls):
        cls.probe.close()
        cls.stop_service()
        cls.board.stop()

    def test_1_telemetry_goes_through(self):
        q = self.probe
        self.assertAlmostEqual(q.rate('/rk1/power/rails', 3.0), 5.0, delta=0.7)
        b = q.last('/rk1/power/board')
        self.assertEqual((b.connected, b.firmware, b.schema_matches), (True, '0.1.2+0000051a', True))
        self.assertEqual((b.rx_lost, b.rx_damaged), (0, 0))

    def test_2_node_and_service_fill_one_host_state(self):
        """The node knows ROS, the service knows the module."""
        self.assertTrue(self.probe.wait(lambda: self.board.host and self.board.host.module_temperature == 5125))
        h = self.board.host
        self.assertEqual((h.state, h.module_type, h.module_power), (1, p.ModuleType.T4000, 432))
        self.assertEqual(self.system.set_modes[-1], 1)
        n = len([1 for t, _ in self.board.received if t == h.ID])
        time.sleep(3.0)
        self.assertLessEqual(len([1 for t, _ in self.board.received if t == h.ID]) - n, 8)     # one sender, not two

    def test_3_commands(self):
        r = self.probe.call(SetOutput, '/rk1/power/set_output', channel='CAMERA_B', action=SetOutput.Request.OFF)
        self.assertTrue(r.success, r.message)
        self.assertEqual(self.board.outputs[p.Channel.CAMERA_B], p.ChannelStatus.OFF)
        self.board.drop_acks = 1
        r = self.probe.call(SetOutput, '/rk1/power/set_output', channel='CAMERA_B', action=SetOutput.Request.ON)
        self.assertTrue(r.success, r.message)

    def test_4_service_starts_again(self):
        q = self.probe
        self.stop_service()
        self.assertIsNotNone(q.wait_for('/rk1/power/board', lambda m: not m.connected, 10))
        self.start_service()
        self.assertIsNotNone(q.wait_for('/rk1/power/board', lambda m: m.connected, 10))
        self.assertIsNotNone(q.wait_for('/rk1/power/rails', limit=5))

    def test_5_limit(self):
        self.board.set_limit(p.LimitRequest.REDUCE, 1, 45)
        self.assertTrue(self.probe.wait(lambda: self.system.set_modes[-1] == 2))
        self.board.set_limit(p.LimitRequest.NORMAL)
        self.assertTrue(self.probe.wait(lambda: self.system.set_modes[-1] == 1))

    def test_6_the_node_ends_the_system_not_the_service(self):
        q = self.probe
        self.board.set_state(p.PowerState.STOPPING, p.PowerReason.IGNITION_OFF, 90)
        self.assertIsNotNone(q.wait_for('/rk1/power/shutdown_request', lambda m: m.active))
        self.assertTrue(q.wait(lambda: self.board.shutdowns, 8), 'no SHUTDOWN')
        self.assertTrue(q.wait(lambda: os.path.exists(f'{DIR}/off')), 'poweroff_command did not run')
        self.assertEqual(self.system.offs, [])
        self.assertEqual([(m.action, m.timeout) for m in self.board.shutdowns], [(p.ShutdownAction.POWER_OFF, 60)])


@launch_testing.post_shutdown_test()
class TestExit(unittest.TestCase):
    def test_exit_code(self, proc_info, node):
        launch_testing.asserts.assertExitCodes(proc_info, process=node)
