# SPDX-License-Identifier: Apache-2.0
"""radar_guard_node behind two simulated radars and a made up /sys/class/net."""
import atexit
import os
import shutil
import tempfile
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
from diagnostic_msgs.msg import DiagnosticArray
from sensor_msgs.msg import PointCloud2

from rk1_hw_sim.testing import Probe, stamp_ns

NET = tempfile.mkdtemp(prefix='rk1_net_')
atexit.register(shutil.rmtree, NET, True)


def interface(name, flags, mtu):
    os.makedirs(f'{NET}/{name}/statistics', exist_ok=True)
    for f, v in (('flags', flags), ('mtu', mtu), ('statistics/rx_packets', 1000), ('statistics/rx_dropped', 0)):
        with open(f'{NET}/{name}/{f}', 'w') as out:
            out.write(f'{v}\n')


def generate_test_description():
    interface('radar0', '0x40081', 72)
    interface('radar1', '0x40081', 16)
    # The third radar has no interface and no data.
    guard = launch_ros.actions.Node(
        package='rk1_radar', executable='radar_guard_node', namespace='/rk1', output='screen',
        parameters=[{'names': ['front', 'rear', 'side'], 'driver_topics': [f'/rk1/smart_radar/can_targets_{i}' for i in range(3)],
                     'frame_ids': ['radar_front_link', 'radar_rear_link', 'radar_side_link'], 'delays': [0.0, 0.0, 0.0],
                     'can_interfaces': ['radar0', 'radar1', 'radar2'], 'sysfs_net': NET}])
    sims = [launch_ros.actions.Node(
        package='rk1_radar', executable='radar_sim_node', namespace='/rk1', name=f'sim{i}', output='screen',
        parameters=[{'driver_topics': [f'/rk1/smart_radar/can_targets_{i}'], 'stamp_offset': offset}])
        for i, offset in ((0, -0.03), (1, -1e6))]     # the second one stamps with a wrong clock
    return launch.LaunchDescription([guard, *sims, launch_testing.actions.ReadyToTest()]), {'nodes': [guard, *sims]}


class TestRadarGuard(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.probe = q = Probe()
        q.listen(PointCloud2, '/rk1/radar/front/targets')
        q.listen(PointCloud2, '/rk1/radar/rear/targets')
        q.listen(PointCloud2, '/rk1/smart_radar/can_targets_0')
        q.listen(DiagnosticArray, '/diagnostics')
        assert q.wait(lambda: q.last('/rk1/radar/front/targets') and q.last('/rk1/radar/rear/targets'))

    @classmethod
    def tearDownClass(cls):
        cls.probe.close()

    def status(self, name, condition):
        q = self.probe
        q.messages['/diagnostics'].clear()

        def find():
            return [s for a in q.messages['/diagnostics'] for s in a.status if s.name.endswith(name) and condition(s)]
        self.assertTrue(q.wait(find, 6.0), [(s.name, s.message) for a in q.messages['/diagnostics'] for s in a.status])
        return find()[0]

    def test_rate_and_frame(self):
        q = self.probe
        self.assertAlmostEqual(q.rate('/rk1/radar/front/targets', 3.0), 1 / 0.055, delta=2)
        self.assertEqual(q.last('/rk1/radar/front/targets').header.frame_id, 'radar_front_link')
        self.assertEqual(q.last('/rk1/radar/rear/targets').header.frame_id, 'radar_rear_link')
        self.assertEqual(q.last('/rk1/radar/front/targets').width, 40)

    def test_stamps(self):
        q = self.probe
        time.sleep(1.0)
        given = {stamp_ns(m) for m in q.messages['/rk1/smart_radar/can_targets_0']}
        kept = [stamp_ns(m) in given for m in q.messages['/rk1/radar/front/targets'][-15:-2]]
        self.assertTrue(all(kept))
        for m, a in list(zip(q.messages['/rk1/radar/rear/targets'], q.arrival['/rk1/radar/rear/targets']))[-10:]:
            self.assertLess(abs(a - stamp_ns(m) * 1e-9), 0.05)

    def test_diagnostics(self):
        self.status('radar front', lambda s: s.level == b'\x00')
        s = self.status('radar rear', lambda s: s.level == b'\x01')
        self.assertIn('without CAN FD', s.message)
        self.assertGreater(int({v.key: v.value for v in s.values}['stamps replaced']), 0)
        s = self.status('radar side', lambda s: s.level == b'\x02')
        self.assertIn('no target lists', s.message)
        self.assertIn('no CAN interface radar2', s.message)


@launch_testing.post_shutdown_test()
class TestExit(unittest.TestCase):
    def test_exit_code(self, proc_info, nodes):
        for n in nodes:
            launch_testing.asserts.assertExitCodes(proc_info, process=n)
