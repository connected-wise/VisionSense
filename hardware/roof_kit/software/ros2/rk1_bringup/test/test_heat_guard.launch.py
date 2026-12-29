# SPDX-License-Identifier: Apache-2.0
"""Heat guard with the simulated boards. The part with the services of the lidar driver needs ouster_sensor_msgs, else it is skipped."""
import atexit
import json
import os
import shutil
import tempfile
import time
import unittest

import launch
import launch_testing.actions
import launch_testing.asserts
from diagnostic_msgs.msg import DiagnosticArray
from launch_ros.actions import Node
from rk1_hw_sim import rk_proto as p
from rk1_hw_sim.boards import NavBoard, PowerBoard
from rk1_hw_sim.testing import Probe

from rk1_bringup import kit, rk1_heat

try:
    from ouster_sensor_msgs.srv import GetConfig, SetConfig
except ImportError:
    GetConfig = SetConfig = None

DIR = tempfile.mkdtemp(prefix='rk1_heat_')
atexit.register(shutil.rmtree, DIR, True)
DRIVER = f'{kit.NS}/lidar/top/os_driver'


def generate_test_description():
    os.makedirs(f'{DIR}/host')
    with open(f'{DIR}/host.conf', 'w', encoding='ascii') as f:
        f.write('[heat]\n')
    boards = [Node(package='rk1_hw', executable=f'{k}_node', namespace='rk1', output='screen', parameters=[{'device': f'{DIR}/{k}', **more}])
              for k, more in (('power', {'poweroff_command': ['true'], 'inside_fan_root': ''}), ('nav', {'rmc_port': -1}))]
    guard = Node(package='rk1_bringup', executable='heat_guard', namespace='rk1', output='screen',
                 parameters=[{'host_folder': f'{DIR}/host', 'config': f'{DIR}/host.conf', 'lidar_driver': DRIVER}])
    return launch.LaunchDescription([*boards, guard, launch_testing.actions.ReadyToTest()])


class TestHeatGuard(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.power, cls.nav = PowerBoard(f'{DIR}/power'), NavBoard(f'{DIR}/nav')
        cls.power.start_thread()
        cls.nav.start_thread()
        cls.probe = Probe()
        cls.probe.listen(DiagnosticArray, '/diagnostics')
        cls.conf = {'operating_mode': 'NORMAL', 'udp_port_lidar': 7502, 'udp_dest': '192.168.60.1'}
        if GetConfig:
            cls.probe.node.create_service(GetConfig, f'{DRIVER}/get_config', cls.get)
            cls.probe.node.create_service(SetConfig, f'{DRIVER}/set_config', cls.set)

    @classmethod
    def tearDownClass(cls):
        cls.probe.close()
        cls.power.stop()
        cls.nav.stop()

    @classmethod
    def get(cls, _, response):
        response.config = json.dumps(cls.conf)
        return response

    @classmethod
    def set(cls, request, response):
        with open(request.config_file) as f:
            response.config = f.read()
        cls.file = request.config_file
        cls.conf = json.loads(response.config)
        return response

    def says(self, name, level, word, limit=15.0):
        def ok(a):
            return any(s.name == f'heat: {name}' and s.level == level and word in s.message for s in a.status)
        found = self.probe.wait_for('/diagnostics', ok, limit)
        last = [s.message for a in self.probe.messages['/diagnostics'][-9:] for s in a.status if s.name.startswith('heat')]
        self.assertIsNotNone(found, last)

    def lidar_on(self, on):
        return self.probe.wait(lambda: bool(self.power.outputs[p.Channel.LIDAR_A] == p.ChannelStatus.ON) == on, 20)

    def test_1_module_and_drive(self):
        self.says('module and drive', b'\x02', 'rk1-powerd does not report')
        rule = rk1_heat.Power(rk1_heat.settings(section={}), True)
        for drive, level, word in ((60.0, b'\x00', 'U11 about 85 degC'), (80.0, b'\x01', 'half the rate'), (83.0, b'\x02', 'recording stopped')):
            rk1_heat.Report.write(rule, rule.step(0.0, drive, 80.0, 100.0), 80.0, f'{DIR}/host/heat')
            self.says('module and drive', level, word)
        # A reading that is missing and a mistake in the file of the host. Both are no good state.
        rule = rk1_heat.Power(rk1_heat.settings(section={}), True)
        rk1_heat.Report.write(rule, rule.step(0.0, 60.0, None, 100.0), None, f'{DIR}/host/heat')
        self.says('module and drive', b'\x01', 'module unknown')
        rule = rk1_heat.Power(rk1_heat.settings(section={'pad_p14': 'no'}), False)
        rk1_heat.Report.write(rule, rule.step(0.0, 60.0, 50.0, 70.0), 50.0, f'{DIR}/host/heat')
        self.says('module and drive', b'\x01', 'U11 unknown')
        rule = rk1_heat.Power(rk1_heat.settings(section={'drive_stop': '82 degC'}), True)
        rk1_heat.Report.write(rule, rule.step(0.0, 60.0, 80.0, 100.0), 80.0, f'{DIR}/host/heat')
        self.says('module and drive', b'\x02', 'drive_stop = 82 degC')

    def test_2_normal(self):
        self.says('lidar', b'\x00' if GetConfig else b'\x01', 'normal' if GetConfig else 'ouster_sensor_msgs')
        self.assertTrue(self.lidar_on(True))

    @unittest.skipUnless(GetConfig, 'ouster_sensor_msgs is not installed')
    def test_3_standby(self):
        self.nav.temperature = 83.0
        self.says('lidar', b'\x02', 'is in standby', 25)
        self.assertEqual(self.conf, {'operating_mode': 'STANDBY', 'udp_port_lidar': 7502, 'udp_dest': '192.168.60.1'})
        self.assertFalse(os.path.exists(self.file))
        self.assertTrue(self.lidar_on(True))
        self.nav.temperature = 60.0
        self.says('lidar', b'\x00', 'normal', 25)
        self.assertEqual(self.conf['operating_mode'], 'NORMAL')

    def test_4_off_and_on(self):
        self.nav.temperature = 86.0
        self.assertTrue(self.lidar_on(False))
        self.says('lidar', b'\x02', 'switched off')
        self.nav.temperature = 81.0
        time.sleep(3.0)
        self.assertTrue(self.lidar_on(False))
        self.nav.temperature = 60.0
        self.assertTrue(self.lidar_on(True))
        self.says('lidar', b'\x00' if GetConfig else b'\x01', 'normal' if GetConfig else 'ouster_sensor_msgs', 25)

    def test_5_somebody_switches_the_lidar_off(self):
        self.power.outputs[p.Channel.LIDAR_A] = p.ChannelStatus.OFF
        self.says('lidar', b'\x01', 'LIDAR_A is OFF')
        time.sleep(3.0)
        self.assertTrue(self.lidar_on(False))
        self.power.outputs[p.Channel.LIDAR_A] = p.ChannelStatus.ON
        self.says('lidar', b'\x00' if GetConfig else b'\x01', 'normal' if GetConfig else 'ouster_sensor_msgs', 25)


@launch_testing.post_shutdown_test()
class TestExit(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)
