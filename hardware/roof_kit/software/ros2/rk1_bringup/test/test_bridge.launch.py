# SPDX-License-Identifier: Apache-2.0
"""Launch files that start programs which cannot run here, with stand-ins: the bridge to visionconnect and both sensor drivers."""
import atexit
import json
import os
import shutil
import signal
import sys
import tempfile
import unittest

import launch
import launch_testing.actions
import launch_testing.asserts
import yaml
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.qos import DurabilityPolicy, QoSProfile
from std_msgs.msg import String

from rk1_bringup import kit
from rk1_hw_sim.testing import Probe

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
import stand_ins  # noqa: E402

DIR = tempfile.mkdtemp(prefix='rk1_bridge_')
atexit.register(shutil.rmtree, DIR, True)
NODES = ['detect', 'classify', 'lanedet', 'adas', 'bev', 'gui', 'dashboard']
# A few values of config/config.yaml of this repository.
CONFIG = {
    'ui': {'display': False, 'dashboard': True}, 'stereo': {'main_eye': 'left'}, 'camera_stereo': {'ros__parameters': {'width': 3840}},
    'detect': {'ros__parameters': {'model': 'yolo26_cw.engine', 'thresholds': [0.4, 0.45]}},
    'classify': {'ros__parameters': {'model': 'classify.engine'}}, 'lanedet': {'ros__parameters': {'crop_ratio': 0.6}},
    'gui': {'ros__parameters': {'enable_3d_boxes': True}}, 'bev': {'ros__parameters': {'bev_width': 480, 'camera_height_m': 1.2}},
    'adas': {'ros__parameters': {'ref_center_x_normalized': 0.65}}}


def generate_test_description():
    stand_ins.make_prefix(f'{DIR}/prefix')
    os.makedirs(f'{DIR}/prefix/share/visionconnect/config')
    with open(f'{DIR}/prefix/share/visionconnect/config/config.yaml', 'w') as f:
        yaml.safe_dump(CONFIG, f)
    os.environ['ROS_HOME'] = f'{DIR}/ros'

    def include(name, **arguments):
        return launch.actions.IncludeLaunchDescription(PythonLaunchDescriptionSource(kit.share('launch', f'{name}.launch.py')),
                                                       launch_arguments=arguments.items())
    return launch.LaunchDescription([
        *kit.transport(),
        include('hw', sim='true', sim_dir=f'{DIR}/sim'),
        include('cameras', sim='true', cameras='front_wide,rear_wide', calibration_dir=DIR),
        include('visionsense_bridge', calibration_dir=DIR),
        include('radars', sim='false', radars='all'),
        include('lidar', sim='false', hostname='10.0.0.9'),
        launch_testing.actions.ReadyToTest()])


class TestBridge(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.probe = q = Probe()
        for n in [*NODES, 'camera_stereo', 'imu_gps', 'smartmicro_radar_node_exe', 'os_driver']:
            q.listen(String, f'/stand_in/{n}', QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL))
        assert q.wait(lambda: all(q.last(f'/stand_in/{n}') for n in [*NODES, 'smartmicro_radar_node_exe', 'os_driver']), 60)

    @classmethod
    def tearDownClass(cls):
        cls.probe.close()

    def report(self, name):
        return json.loads(self.probe.last(f'/stand_in/{name}').data)

    def test_1_every_input_gets_its_data(self):
        expect = {
            'detect': {'image_in': 'camera_front_wide_optical'}, 'lanedet': {'image_in': 'camera_front_wide_optical'},
            'classify': {'signs_in': 'detect/signs'}, 'adas': {'lanes_in': 'lanedet/lanes'},
            'bev': {'detect_in': 'detect/detections', 'lanes_in': 'lanedet/lanes', 'adas_in': 'adas/adas_alerts',
                    '/imu_gps/imu/data': 'imu_link_frd', '/imu_gps/gps/fix': 'gps_link', '/imu_gps/gps/velocity': 'gps_link'},
            'gui': {'image_in': 'camera_front_wide_optical', 'detect_in': 'detect/detections', 'signs_in': 'classify/signs',
                    'lanes_in': 'lanedet/lanes', 'adas_in': 'adas/adas_alerts', '/bev/image': '', '/imu_gps/imu/data': 'imu_link',
                    '/imu_gps/gps/fix': 'gps_link'},
            'dashboard': {'image_in': 'camera_front_wide_optical', 'image_in_right': 'camera_rear_wide_optical', 'gui_in': '', 'bev_in': '',
                          'detect_in': 'detect/detections', 'signs_in': 'detect/signs', 'lanes_in': 'lanedet/lanes', 'gps_in': 'gps_link',
                          'imu_in': 'imu_link'}}

        def missing():
            return [(n, t) for n, topics in expect.items() for t in topics if self.report(n)['seen'].get(t, {'count': 0})['count'] < 5]
        self.assertTrue(self.probe.wait(lambda: not missing(), 40), missing())
        for n, topics in expect.items():
            r = self.report(n)
            self.assertEqual(r['name'], f'/{n}/{n}')
            for t, frame in topics.items():
                self.assertEqual(r['seen'][t]['frame'], frame, (n, t))
                if t.startswith('image_in'):
                    self.assertEqual(r['seen'][t]['size'], [960, 768, 'rgb8'])

    def test_2_heading_and_speed_for_bev(self):
        """The simulated car drives a circle to the left: positive about z up, so negative in the frame that bev wants."""
        q = self.probe
        self.assertTrue(q.wait(lambda: 'z' in self.report('bev')['seen']['/imu_gps/imu/data'] and 'x' in self.report('bev')['seen'][
            '/imu_gps/gps/velocity']))
        bev, gui = self.report('bev')['seen'], self.report('gui')['seen']
        self.assertGreater(gui['/imu_gps/imu/data']['z'][0], 0.01)
        self.assertLess(bev['/imu_gps/imu/data']['z'][0], -0.01)
        self.assertAlmostEqual(bev['/imu_gps/imu/data']['z'][1], -9.8, delta=0.5)
        self.assertGreater(bev['/imu_gps/gps/velocity']['x'], 5.0)       # the speed, whatever the direction is

    def test_3_parameters(self):
        self.assertEqual(self.report('detect')['parameters']['thresholds'], [0.4, 0.45])
        a = self.report('adas')['parameters']
        self.assertEqual((a['image_width'], a['image_height'], a['ref_center_x_normalized']), (960, 768, 0.5))
        b = self.report('bev')['parameters']
        self.assertAlmostEqual(b['camera_height_m'], 1.885, places=6)
        self.assertEqual(b['bev_width'], 480)
        with open(b['calibration_file']) as f:
            c = yaml.safe_load(f)
        self.assertEqual((c['image_width'], c['image_height']), (960, 768))
        for got, want in zip(c['K_left']['data'], [466.15, 0, 479.5, 0, 466.15, 383.5, 0, 0, 1]):
            self.assertAlmostEqual(got, want)
        g = self.report('gui')['parameters']
        self.assertEqual((g['display'], g['enable_3d_boxes']), (False, False))

    def test_4_replaced_nodes_do_not_run(self):
        self.assertIsNone(self.probe.last('/stand_in/camera_stereo'))
        self.assertIsNone(self.probe.last('/stand_in/imu_gps'))

    def test_5_radar_driver(self):
        r = self.report('smartmicro_radar_node_exe')
        self.assertEqual(r['name'], '/rk1/smart_radar')
        p = r['parameters']
        self.assertEqual(p['master_data_serial_type'], 'can_based')
        self.assertEqual([p[f'adapters.adapter_{i}.hw_iface_name'] for i in range(5)], [f'radar{i}' for i in range(5)])
        self.assertEqual(p['sensors.sensor_0.model'], 'umrra4_can_v2_0_0')
        self.assertEqual(p['sensors.sensor_4.uifname'], 'umrr9f_t169_automotive')
        self.assertEqual(p['sensors.sensor_4.frame_id'], 'radar_rear_right_link')

    def test_6_lidar_driver_is_activated_also_after_a_crash(self):
        q = self.probe
        self.assertTrue(q.wait(lambda: self.report('os_driver')['states'] == ['configure', 'activate']), self.report('os_driver'))
        r = self.report('os_driver')
        self.assertEqual(r['name'], '/rk1/lidar/top/os_driver')
        p = r['parameters']
        self.assertEqual((p['sensor_hostname'], p['lidar_mode'], p['point_cloud_frame'], p['pub_static_tf'], p['ptp_utc_tai_offset']),
                         ('10.0.0.9', '2048x10', 'lidar_top_base_link', False, -37.0))
        os.kill(r['pid'], signal.SIGKILL)
        self.assertTrue(q.wait(lambda: self.report('os_driver')['pid'] != r['pid'] and self.report('os_driver')['states'] == [
            'configure', 'activate'], 30), self.report('os_driver'))


@launch_testing.post_shutdown_test()
class TestExit(unittest.TestCase):
    def test_exit_code(self, proc_info):
        for name in proc_info.process_names():
            codes = [0, -9] if 'os_driver' in name else [0]
            launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=codes, process=name)
