# SPDX-License-Identifier: Apache-2.0
"""kit.launch.py sim:=true: topics, types, rates, frames, transforms and QoS of the whole kit."""
import atexit
import os
import shutil
import signal
import subprocess
import tempfile
import time
import unittest

import launch
import launch_testing.actions
import launch_testing.asserts
import rclpy.time
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
from launch.launch_description_sources import PythonLaunchDescriptionSource
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rosidl_runtime_py.utilities import get_message
from sensor_msgs.msg import Image, Imu, NavSatFix
from tf2_ros import Buffer, TransformListener

from rk1_bringup import kit
from rk1_hw_sim.testing import Probe, stamp_ns
from rk1_msgs.msg import CameraFrame, CameraTrigger, KitHealth, PowerState, TimeStatus
from sensor_msgs.msg import LaserScan, PointCloud2

DIR = tempfile.mkdtemp(prefix='rk1_sim_')
atexit.register(shutil.rmtree, DIR, True)
SENSORS = kit.sensors()
CAMERAS = [c['name'] for c in SENSORS['cameras']]


def generate_test_description():
    return launch.LaunchDescription([
        launch.actions.IncludeLaunchDescription(
            PythonLaunchDescriptionSource(kit.share('launch', 'kit.launch.py')),
            launch_arguments={'sim': 'true', 'sim_dir': DIR, 'calibration_dir': ''}.items()),
        launch_testing.actions.ReadyToTest()])


class TestSim(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.probe = q = Probe()
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        q.listen(PowerState, '/rk1/power/state', latched)
        q.listen(KitHealth, '/rk1/health')
        q.listen(TimeStatus, '/rk1/time/status')
        q.listen(CameraTrigger, '/rk1/camera/trigger')
        q.listen(DiagnosticArray, '/diagnostics')
        q.listen(LaserScan, '/rk1/lidar/top/scan')
        for c in CAMERAS:
            q.listen(CameraFrame, f'/rk1/camera/{c}/frame')
        nav = SENSORS['navigation']
        q.listen(Imu, nav['imu']['topic'])
        q.listen(NavSatFix, nav['fix']['topic'])
        q.listen(TwistStamped, nav['velocity']['topic'])
        q.listen(Imu, nav['heading']['topic'])
        for r in SENSORS['radars']:
            q.listen(PointCloud2, r['topic'])
        cls.buffer = Buffer()
        cls.listener = TransformListener(cls.buffer, q.node)
        assert q.wait(lambda: all(q.last(f'/rk1/camera/{c}/frame') for c in CAMERAS), 30), 'cameras do not start'

    @classmethod
    def tearDownClass(cls):
        cls.probe.close()

    def test_01_health(self):
        q = self.probe
        # The cameras are not calibrated. That is the only thing the monitor may name, apart from lags of a busy test machine.
        m = q.wait_for('/rk1/health', lambda m: m.level == KitHealth.WARN and sum('not calibrated' in t for t in m.messages) == 6, 25)
        self.assertIsNotNone(m, q.last('/rk1/health'))
        self.assertEqual(q.last('/rk1/power/state').state, PowerState.RUNNING)
        self.assertTrue(q.last('/rk1/time/status').utc_valid)

    def test_02_rates_and_frames(self):
        q, nav = self.probe, SENSORS['navigation']
        expect = {nav[k]['topic']: (nav[k]['rate_hz'], nav[k]['frame_id']) for k in ('imu', 'fix', 'velocity', 'heading')}
        expect.update({f'/rk1/camera/{c["name"]}/frame': (c['rate_hz'], c['frame_id']) for c in SENSORS['cameras']})
        expect.update({r['topic']: (18.2, r['frame_id']) for r in SENSORS['radars']})
        expect['/rk1/lidar/top/scan'] = (10, SENSORS['lidars'][0]['frame_id'])
        time.sleep(4.0)
        for t, (rate, frame) in expect.items():
            # From the stamps, because this probe can lag behind on a busy computer.
            stamps = [stamp_ns(m) for m in q.messages[t][-int(3 * rate):]]
            got = 1e9 * (len(stamps) - 1) / (stamps[-1] - stamps[0])
            print(f'{t}: {got:.1f} Hz', flush=True)
            self.assertAlmostEqual(got, rate, delta=0.05 * rate, msg=t)
            self.assertEqual(q.last(t).header.frame_id, frame)

    def test_03_all_cameras_show_the_same_moment(self):
        q = self.probe
        sets = [{(stamp_ns(m), m.trigger_frame) for m in q.messages[f'/rk1/camera/{c}/frame'][-90:-10]} for c in CAMERAS]
        self.assertGreater(len(set.intersection(*sets)), 40)

    def test_04_one_clock(self):
        """Every stamp is UTC and not older than the way through the kit."""
        q = self.probe
        for t in ('/rk1/lidar/top/scan', '/rk1/nav/imu/data_raw', '/rk1/nav/fix', '/rk1/camera/trigger', '/rk1/radar/front/targets',
                  '/rk1/camera/front_wide/frame'):
            ages = sorted(a - stamp_ns(m) * 1e-9 for m, a in zip(q.messages[t][-20:], q.arrival[t][-20:]))
            self.assertGreater(ages[0], -0.002, t)
            self.assertLess(ages[len(ages) // 2], 0.35, t)
        for m in q.messages['/rk1/lidar/top/scan'][-5:]:
            self.assertEqual(stamp_ns(m) % 100000000, 0)

    def test_05_transforms(self):
        frames = [s['frame_id'] for k in ('cameras', 'lidars', 'radars') for s in SENSORS[k]] + ['imu_link', 'gps_link', 'rk1_kit_link']
        self.assertTrue(self.probe.wait(lambda: all(self.buffer.can_transform('base_link', f, rclpy.time.Time()) for f in frames)))
        t = self.buffer.lookup_transform('base_link', 'lidar_top_base_link', rclpy.time.Time()).transform.translation
        self.assertAlmostEqual(t.z, 1.765 + 0.222, places=6)
        # Optical frame: z looks forward and 4 degrees down.
        r = self.buffer.lookup_transform('base_link', 'camera_front_wide_optical', rclpy.time.Time()).transform.rotation
        x = 2 * (r.x * r.z + r.w * r.y)
        z = 1 - 2 * (r.x ** 2 + r.y ** 2)
        self.assertAlmostEqual(x, 0.99756, places=4)
        self.assertAlmostEqual(z, -0.06976, places=4)

    def test_06_types_and_qos(self):
        """Every topic of sensors.yaml has the type written there, and one publisher that fits to the existing nodes."""
        n = self.probe.node
        nav = SENSORS['navigation']
        images = [(c['topics'][k], c['type'], ReliabilityPolicy.BEST_EFFORT) for c in SENSORS['cameras'] for k in ('image', 'image_half')]
        clouds = [(s['topic'], s['type'], ReliabilityPolicy.RELIABLE) for k in ('lidars', 'radars') for s in SENSORS[k]]
        # bev and gui read these with a reliable subscription. A best effort publisher would give them nothing.
        motion = [(nav[k]['topic'], nav[k]['type'], ReliabilityPolicy.RELIABLE) for k in ('imu', 'fix', 'velocity', 'heading')]
        for topic, kind, reliability in images + clouds + motion:
            get_message(kind)
            info = n.get_publishers_info_by_topic(topic)
            self.assertEqual(len(info), 1, topic)
            self.assertEqual(info[0].topic_type, kind, topic)
            self.assertEqual(info[0].qos_profile.reliability, reliability, topic)
            self.assertEqual(info[0].qos_profile.durability, DurabilityPolicy.VOLATILE, topic)

    def test_07_large_messages_get_through(self):
        q = self.probe
        old = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        c = SENSORS['cameras'][0]
        for topic, kind in ((c['topics']['image'], Image), (c['topics']['image_half'], Image), ('/rk1/lidar/top/points', PointCloud2)):
            q.listen(kind, topic, old)
        self.assertTrue(q.wait(lambda: q.last(c['topics']['image']) and q.last(c['topics']['image_half']), 10))
        raw, half = q.last(c['topics']['image']), q.last(c['topics']['image_half'])
        self.assertEqual((raw.encoding, raw.width, raw.height, len(raw.data)), ('uyvy', 1920, 1536, 1920 * 1536 * 2))
        self.assertEqual((half.encoding, half.width, half.height, len(half.data)), ('rgb8', 960, 768, 960 * 768 * 3))
        for t in (c['topics']['image'], c['topics']['image_half'], '/rk1/lidar/top/points'):
            print(f'{t}: {q.rate(t, 3.0):.1f} Hz in Python', flush=True)
        p = q.last('/rk1/lidar/top/points')
        self.assertEqual((p.height, p.width, p.point_step), (128, 512, 48))

    def test_08_a_dead_node_comes_back(self):
        """The camera process dies. The monitor sees it, the launch system starts it again."""
        q = self.probe
        out = subprocess.run(['pgrep', '-f', 'camera_node.*__ns:=/rk1/camera/left_cross'], capture_output=True, text=True).stdout.split()
        own = [int(p) for p in out if self.of_this_test(int(p))]
        self.assertEqual(len(own), 1)
        with open(f'/proc/{own[0]}/environ') as f:
            self.assertIn('fastdds_rk1.xml', f.read())
        os.kill(own[0], signal.SIGKILL)
        self.assertIsNotNone(q.wait_for('/rk1/health', lambda m: m.level == KitHealth.ERROR and any(
            'left_cross' in t for t in m.messages), 8))
        self.assertIsNotNone(q.wait_for('/rk1/camera/left_cross/frame', limit=10))
        self.assertIsNotNone(q.wait_for('/rk1/health', lambda m: m.level != KitHealth.ERROR, 15), q.last('/rk1/health'))

    @staticmethod
    def of_this_test(pid):
        """A child of this process. Other tests can run at the same time."""
        while pid > 1:
            if pid == os.getpid():
                return True
            with open(f'/proc/{pid}/stat') as f:
                pid = int(f.read().rsplit(')', 1)[1].split()[1])
        return False


@launch_testing.post_shutdown_test()
class TestExit(unittest.TestCase):
    def test_exit_code(self, proc_info):
        for name in proc_info.process_names():
            codes = [0, -9] if 'camera_node' in name else [0]
            launch_testing.asserts.assertExitCodes(proc_info, allowable_exit_codes=codes, process=name)
