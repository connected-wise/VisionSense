# SPDX-License-Identifier: Apache-2.0
"""Recorder with the simulated boards and one camera: files, topics, stop before the kit switches off, full disk."""
import atexit
import glob
import os
import shutil
import tempfile
import threading
import time
import unittest

import launch
import launch_testing.actions
import launch_testing.asserts
import rosbag2_py
import yaml
from diagnostic_msgs.msg import DiagnosticArray
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rk1_msgs.msg import RecordingStatus, ShutdownRequest
from sensor_msgs.msg import Image
from std_srvs.srv import SetBool

from rk1_bringup import kit, rk1_heat
from rk1_hw_sim.testing import Probe

DIR = tempfile.mkdtemp(prefix='rk1_rec_')
atexit.register(shutil.rmtree, DIR, True)
LATCHED = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def generate_test_description():
    os.makedirs(f'{DIR}/calibration')
    with open(f'{DIR}/calibration/other.yaml', 'w') as f:
        f.write('{}\n')
    def include(name, **arguments):
        return launch.actions.IncludeLaunchDescription(PythonLaunchDescriptionSource(kit.share('launch', f'{name}.launch.py')),
                                                       launch_arguments=arguments.items())
    parts = [include('kit', sim='true', sim_dir=f'{DIR}/sim', cameras='front_wide', radars='front'),
             include('recording', profile='front', directory=f'{DIR}/data', calibration_dir=f'{DIR}/calibration',
                     disk_limit='0.999')]        # the disk of a test machine can be rather full
    full = Node(package='rk1_bringup', executable='recorder', name='recorder', namespace='full', output='screen',
                parameters=[{'directory': f'{DIR}/full', 'autostart': True, 'disk_limit': 0.0}])
    os.makedirs(f'{DIR}/clocks')
    late = Node(package='rk1_bringup', executable='recorder', name='recorder', namespace='late', output='screen',
                parameters=[{'directory': f'{DIR}/late', 'profile': 'front', 'autostart': True, 'disk_limit': 0.999,
                             'time_folder': f'{DIR}/clocks'}])
    return launch.LaunchDescription([*parts, full, late, launch_testing.actions.ReadyToTest()])


class TestRecorder(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.probe = q = Probe()
        q.listen(RecordingStatus, '/rk1/recording/status', LATCHED)
        q.listen(RecordingStatus, '/full/recording/status', LATCHED)
        q.listen(RecordingStatus, '/late/recording/status', LATCHED)
        q.listen(DiagnosticArray, '/diagnostics')
        # This test plays the power node, so that the boards do not really go down.
        cls.stop = q.node.create_publisher(ShutdownRequest, '/rk1/power/shutdown_request', LATCHED)
        assert q.wait(lambda: q.last('/rk1/recording/status'), 30)

    @classmethod
    def tearDownClass(cls):
        cls.probe.close()

    def folders(self):
        return sorted(glob.glob(f'{DIR}/data/rk1_*'))

    def active(self, on, limit=20):
        self.assertTrue(self.probe.wait(lambda: self.probe.last('/rk1/recording/status').active == on, limit),
                        self.probe.last('/rk1/recording/status'))

    @staticmethod
    def read(path, topics):
        """Arrival times of the messages, from the file."""
        reader, times = rosbag2_py.SequentialReader(), {t: [] for t in topics}
        reader.open(rosbag2_py.StorageOptions(uri=path, storage_id='mcap'), rosbag2_py.ConverterOptions('cdr', 'cdr'))
        reader.set_filter(rosbag2_py.StorageFilter(topics=topics))
        while reader.has_next():
            topic, _, t = reader.read_next()
            times[topic].append(t)
        return times

    def test_1_waits_for_the_service(self):
        time.sleep(1.0)
        self.assertFalse(self.probe.last('/rk1/recording/status').active)
        self.assertEqual(self.folders(), [])

    def test_2_records_everything(self):
        r = self.probe.call(SetBool, '/rk1/recording/set_active', data=True)
        self.assertTrue(r.success, r.message)
        self.active(True)
        time.sleep(9.0)
        s = self.probe.last('/rk1/recording/status')
        self.assertEqual(s.profile, 'front')
        self.assertGreater(s.bytes, 1000)
        self.assertGreater(s.duration, 7.0)
        self.assertTrue(self.probe.call(SetBool, '/rk1/recording/set_active', data=False).success)
        self.active(False)
        path = self.folders()[0]
        self.assertEqual(path, r.message)
        for f in ('sensors.yaml', 'rk1.urdf', 'recording.yaml', 'calibration/other.yaml', 'bag/metadata.yaml'):
            self.assertTrue(os.path.isfile(f'{path}/{f}'), f)
        with open(f'{path}/recording.yaml') as f:
            self.assertEqual(yaml.safe_load(f)['versions']['rk1_bringup'], '0.1.0')
        info = rosbag2_py.Info().read_metadata(f'{path}/bag', 'mcap')
        self.assertEqual(info.storage_identifier, 'mcap')
        seconds = info.duration.nanoseconds * 1e-9 if hasattr(info.duration, 'nanoseconds') else info.duration.total_seconds()
        n = {t.topic_metadata.name: t.message_count for t in info.topics_with_message_count}
        print(f'{seconds:.1f} s', n, flush=True)
        # Latched topics come although they were sent before the recording.
        for t in ('/tf_static', '/robot_description', '/rk1/power/state', '/rk1/power/channels', '/rk1/time/status', '/rk1/health'):
            self.assertGreaterEqual(n.get(t, 0), 1, t)
        # ros2 bag finds the topics one after the other, some only after seconds. From then on nothing may be missing.
        rates = {'/rk1/nav/imu/data_raw': 200, '/rk1/camera/trigger': 30, '/rk1/camera/front_wide/frame': 30, '/rk1/radar/front/targets': 18.2}
        for t, times in self.read(f'{path}/bag', list(rates)).items():
            span = (times[-1] - times[0]) * 1e-9
            print(f'{t}: from {seconds - span:.1f} s on, {(len(times) - 1) / span:.1f} Hz', flush=True)
            self.assertAlmostEqual((len(times) - 1) / span, rates[t], delta=0.05 * rates[t], msg=t)
        self.assertGreater(n['/rk1/camera/front_wide/image_half'], 0.9 * n['/rk1/camera/front_wide/frame'])
        self.assertNotIn('/rk1/camera/front_wide/image_raw', n)
        self.assertNotIn('/rk1/lidar/top/points', n)

    def test_3_closes_the_files_before_the_kit_switches_off(self):
        self.assertTrue(self.probe.call(SetBool, '/rk1/recording/set_active', data=True).success)
        self.active(True)
        time.sleep(4.0)
        t = time.monotonic()
        self.stop.publish(ShutdownRequest(active=True, reason='test', seconds=40.0))
        self.active(False)
        print(f'closed after {time.monotonic() - t:.1f} s', flush=True)
        self.assertLess(time.monotonic() - t, 15.0)          # shutdown_grace of the power node
        self.assertIn('switches off', self.probe.last('/rk1/recording/status').message)
        self.assertTrue(os.path.isfile(f'{self.folders()[-1]}/bag/metadata.yaml'))
        self.assertFalse(self.probe.call(SetBool, '/rk1/recording/set_active', data=True).success)
        # The driver switches the ignition on again: the recording goes on in a new folder.
        n = len(self.folders())
        self.stop.publish(ShutdownRequest(active=False))
        self.active(True)
        self.assertEqual(len(self.folders()), n + 1)
        # test_open_recording_was_closed needs a file with data
        self.assertTrue(self.probe.wait(lambda: self.probe.last('/rk1/recording/status').bytes > 1000000, 15))

    def test_4_full_disk(self):
        s = self.probe.wait_for('/full/recording/status')
        self.assertFalse(s.active)
        self.assertIn('of the disk is free', s.message)
        self.assertTrue(any(d.level == b'\x02' for a in self.probe.messages['/diagnostics'] for d in a.status if d.name == 'recorder: recording'))

    def test_5_waits_for_the_clocks(self):
        """No recording while the host services set the clocks."""
        def waits(word):
            return self.probe.wait_for('/late/recording/status', lambda m: not m.active and word in m.message, 12)
        self.assertIsNotNone(waits('not ready'))
        for name in ('time', 'syncing'):
            with open(f'{DIR}/clocks/{name}', 'w') as f:
                f.write('free\n')
        self.assertIsNotNone(waits('set to GNSS'))
        self.assertFalse(os.path.exists(f'{DIR}/late'))
        os.unlink(f'{DIR}/clocks/syncing')
        self.assertIsNotNone(self.probe.wait_for('/late/recording/status', lambda m: m.active, 12))
        self.assertTrue(self.probe.call(SetBool, '/late/recording/set_active', data=False).success)
        self.assertIsNotNone(self.probe.wait_for('/late/recording/status', lambda m: not m.active, 15))

    def test_6_hot_drive(self):
        """Half of the images above 79 degC, no recording above 82 degC. This test plays rk1-powerd."""
        q, status, topic = self.probe, '/late/recording/status', '/rk1/camera/front_wide/image_half'
        rule = rk1_heat.Power(rk1_heat.settings(section={}), False)
        best = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        q.listen(Image, topic, best)
        drive, ends = [60.0], threading.Event()

        def powerd():
            while not ends.wait(0.5):
                rk1_heat.Report.write(rule, rule.step(time.monotonic(), drive[0], 50.0, 70.0), 50.0, f'{DIR}/clocks/heat')
        threading.Thread(target=powerd, daemon=True).start()
        self.addCleanup(ends.set)
        self.assertTrue(q.call(SetBool, '/late/recording/set_active', data=True).success)
        self.assertIsNotNone(q.wait_for(status, lambda m: m.active and m.message == 'recording'))
        self.assertAlmostEqual(q.rate(topic, 3.0), 30, delta=3)
        drive[0] = 80.0
        self.assertIsNotNone(q.wait_for(status, lambda m: m.active and 'half of the images' in m.message))
        time.sleep(1.5)
        self.assertAlmostEqual(q.rate(topic, 3.0), 15, delta=2)
        drive[0] = 82.5
        self.assertIsNotNone(q.wait_for(status, lambda m: not m.active and 'too hot' in m.message, 15))
        self.assertTrue(os.path.isfile(sorted(glob.glob(f'{DIR}/late/rk1_*'))[-1] + '/bag/metadata.yaml'))
        r = q.call(SetBool, '/late/recording/set_active', data=True)
        self.assertFalse(r.success)
        self.assertIn('82 degC, too hot', r.message)
        self.assertTrue(q.call(SetBool, '/late/recording/set_active', data=False).success)
        time.sleep(2.0)
        self.assertAlmostEqual(q.rate(topic, 3.0), 30, delta=3)      # nothing is recorded, so nothing is halved
        drive[0] = 60.0
        time.sleep(3.0)
        self.assertFalse(q.last(status).active)                      # a new recording is the choice of a person


@launch_testing.post_shutdown_test()
class TestExit(unittest.TestCase):
    def test_exit_code(self, proc_info):
        launch_testing.asserts.assertExitCodes(proc_info)

    def test_open_recording_was_closed(self):
        """The test ended while the recorder was writing."""
        last = sorted(glob.glob(f'{DIR}/data/rk1_*'))[-1]
        self.assertTrue(os.path.isfile(f'{last}/bag/metadata.yaml'))
