# SPDX-License-Identifier: Apache-2.0
"""Three camera nodes with a simulated camera, triggered by the simulated RK-NAV."""
import atexit
import shutil
import tempfile
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
import numpy
from diagnostic_msgs.msg import DiagnosticArray
from rcl_interfaces.srv import SetParameters
from rclpy.parameter import Parameter
from rclpy.qos import QoSProfile, ReliabilityPolicy
from rk1_msgs.msg import CameraFrame, CameraTrigger
from sensor_msgs.msg import CameraInfo, Image

from rk1_hw_sim.boards import NavBoard
from rk1_hw_sim.testing import Probe, stamp_ns

DIR = tempfile.mkdtemp(prefix='rk1_camera_')
atexit.register(shutil.rmtree, DIR, True)
W, H = 640, 512
CALIBRATION = f"""image_width: {W}
image_height: {H}
camera_name: a
camera_matrix: {{rows: 3, cols: 3, data: [300.0, 0.0, 319.5, 0.0, 300.0, 255.5, 0.0, 0.0, 1.0]}}
distortion_model: equidistant
distortion_coefficients: {{rows: 1, cols: 4, data: [0.01, 0.0, 0.0, 0.0]}}
rectification_matrix: {{rows: 3, cols: 3, data: [1.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 1.0]}}
projection_matrix: {{rows: 3, cols: 4, data: [300.0, 0.0, 319.5, 0.0, 0.0, 300.0, 255.5, 0.0, 0.0, 0.0, 1.0, 0.0]}}
"""


def camera(name, **parameters):
    return launch_ros.actions.Node(
        package='rk1_camera', executable='camera_node', name=name, namespace=f'/rk1/camera/{name}', output='screen',
        parameters=[{'source': 'sim', 'width': W, 'height': H, 'frame_id': f'camera_{name}_optical', 'sim.sensor_delay': 0.002,
                     'sensor_delay': 0.002, 'sim.latency': 0.02, **parameters}])


def generate_test_description():
    with open(f'{DIR}/a.yaml', 'w') as f:
        f.write(CALIBRATION)
    nodes = [
        launch_ros.actions.Node(package='rk1_hw', executable='nav_node', output='screen',
                                parameters=[{'device': f'{DIR}/rk_nav', 'rmc_port': -1}]),
        camera('good', calibration_file=f'{DIR}/a.yaml'),
        camera('bad', pixel_format='nv12', raw_every=3, **{'sim.drop_every': 10, 'sim.miss_every': 15, 'sim.damage_every': 7}),
        camera('missing', source='v4l2', device=f'{DIR}/no_camera'),
    ]
    return launch.LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()]), {'nodes': nodes}


class TestCameraNode(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.board = NavBoard(f'{DIR}/rk_nav')
        cls.board.start_thread()
        cls.probe = q = Probe()
        # As the nodes of this repository read images.
        old = QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT)
        q.listen(Image, '/rk1/camera/bad/image_raw', old)
        for n in ('good', 'bad', 'missing'):
            q.listen(Image, f'/rk1/camera/{n}/image_half', old)
            q.listen(CameraFrame, f'/rk1/camera/{n}/frame')
        q.listen(Image, '/rk1/camera/good/image_raw', old)
        q.listen(CameraInfo, '/rk1/camera/good/camera_info')
        q.listen(CameraInfo, '/rk1/camera/good/camera_info_half')
        q.listen(CameraInfo, '/rk1/camera/bad/camera_info')
        q.listen(CameraTrigger, '/rk1/camera/trigger')
        q.listen(DiagnosticArray, '/diagnostics')
        assert q.wait(lambda: q.last('/rk1/camera/good/image_half') and q.last('/rk1/camera/bad/image_half'), 15), 'no images'

    @classmethod
    def tearDownClass(cls):
        cls.probe.close()
        cls.board.stop()

    def diagnostic(self, name, condition, limit=6.0):
        def ok():
            return any(name in s.name and condition(s) for a in self.probe.messages['/diagnostics'][-20:] for s in a.status)
        self.probe.messages['/diagnostics'].clear()
        self.assertTrue(self.probe.wait(ok, limit), [(s.name, s.message) for a in self.probe.messages['/diagnostics'] for s in a.status if name in s.name])

    def test_01_images_have_the_time_of_the_trigger(self):
        q = self.probe
        time.sleep(3.0)
        edges = {stamp_ns(t): t.frame for t in q.messages['/rk1/camera/trigger']}
        images = q.messages['/rk1/camera/good/image_half'][-60:]
        self.assertGreater(len(images), 50)
        for m in images:
            self.assertIn(stamp_ns(m), edges)
        for m in q.messages['/rk1/camera/good/frame'][-60:]:
            self.assertEqual(edges[stamp_ns(m)], m.trigger_frame)
            self.assertEqual(m.stamp_source, CameraFrame.STAMP_TRIGGER_MEASURED)
            self.assertLess(abs(m.capture_offset), 0.001)
        self.assertAlmostEqual(q.rate('/rk1/camera/good/image_half', 3.0), 30, delta=2)

    def test_02_formats(self):
        q = self.probe
        h, r = q.last('/rk1/camera/good/image_half'), q.last('/rk1/camera/good/image_raw')
        self.assertEqual((h.width, h.height, h.step, h.encoding, len(h.data)), (W // 2, H // 2, 3 * W // 2, 'rgb8', 3 * W * H // 4))
        self.assertEqual((r.width, r.height, r.step, r.encoding, len(r.data)), (W, H, 2 * W, 'uyvy', 2 * W * H))
        self.assertEqual(h.header.frame_id, 'camera_good_optical')
        n = q.wait_for('/rk1/camera/bad/image_raw')
        self.assertEqual((n.encoding, n.step, len(n.data)), ('nv12', W, W * H * 3 // 2))
        frames = {stamp_ns(f): f.trigger_frame for f in q.messages['/rk1/camera/bad/frame']}
        self.assertTrue(all(frames[stamp_ns(m)] % 3 == 0 for m in q.messages['/rk1/camera/bad/image_raw'][-20:] if stamp_ns(m) in frames))
        a = numpy.frombuffer(h.data, numpy.uint8).reshape(H // 2, W // 2, 3)
        bars = [tuple(int(v) for v in a[H // 4, W // 16 * (2 * i + 1) // 2]) for i in range(8)]
        want = [(191, 191, 191), (191, 191, 0), (0, 191, 191), (0, 191, 0), (191, 0, 191), (191, 0, 0), (0, 0, 191), (0, 0, 0)]
        for got, w in zip(bars, want):
            for g, x in zip(got, w):
                self.assertAlmostEqual(g, x, delta=3)

    def test_03_camera_info(self):
        q = self.probe
        i, h = q.last('/rk1/camera/good/camera_info'), q.last('/rk1/camera/good/camera_info_half')
        self.assertEqual((i.width, i.k[0], i.k[2], i.distortion_model, i.d[0]), (W, 300.0, 319.5, 'equidistant', 0.01))
        self.assertEqual((h.width, h.k[0], h.k[2]), (W // 2, 150.0, 159.5))
        self.assertEqual(i.header.frame_id, 'camera_good_optical')
        self.assertEqual(q.last('/rk1/camera/bad/camera_info').k[0], 0.0)    # no calibration: K is zero
        self.diagnostic('bad:', lambda s: 'not calibrated' in s.message)

    def test_04_lost_frames_are_counted(self):
        q = self.probe
        a = q.wait_for('/rk1/camera/bad/frame')
        time.sleep(5.0)
        b = q.last('/rk1/camera/bad/frame')
        edges = b.trigger_frame - a.trigger_frame
        got = {k: getattr(b, k) - getattr(a, k) for k in (
            'frames_published', 'frames_lost_capture', 'frames_lost_trigger', 'frames_damaged', 'frames_unmatched', 'order_errors')}
        self.assertGreater(edges, 120)
        self.assertAlmostEqual(got['frames_lost_capture'], edges * (1 / 10 - 1 / 30), delta=3)
        self.assertAlmostEqual(got['frames_lost_trigger'], edges / 15, delta=2)
        self.assertGreater(got['frames_damaged'], 10)
        self.assertEqual((got['frames_unmatched'], got['order_errors']), (0, 0))
        self.assertAlmostEqual(sum(got.values()), edges, delta=1)            # every edge has one place
        edges = {stamp_ns(t): t.frame for t in q.messages['/rk1/camera/trigger']}
        for m in q.messages['/rk1/camera/bad/frame'][-50:]:
            self.assertEqual(edges[stamp_ns(m)], m.trigger_frame)

    def test_05_lost_trigger_message_costs_one_frame(self):
        """The message of an edge gets lost on the serial line. That image must not go out with a wrong time."""
        q = self.probe
        a = q.wait_for('/rk1/camera/good/frame')
        for _ in range(3):
            self.board.skip_edges = 1
            q.wait(lambda: self.board.skip_edges == 0)
            time.sleep(0.4)
        b = q.wait_for('/rk1/camera/good/frame')
        self.assertEqual(b.frames_unmatched - a.frames_unmatched, 3)
        self.assertEqual((b.frames_lost_trigger - a.frames_lost_trigger, b.order_errors - a.order_errors), (0, 0))

    def test_06_no_trigger_no_images(self):
        q = self.probe
        self.board.trigger_on = False
        time.sleep(0.5)
        self.assertEqual(q.rate('/rk1/camera/good/image_half', 1.0), 0.0)
        self.diagnostic('good:', lambda s: s.level == b'\x02' and 'without a trigger' in s.message)
        self.board.trigger_on = True
        self.assertIsNotNone(q.wait_for('/rk1/camera/good/image_half'))
        self.diagnostic('good:', lambda s: s.level == b'\x00')

    def test_07_missing_device(self):
        self.diagnostic('missing:', lambda s: s.level == b'\x02' and 'no_camera' in s.message)


    def test_08_fewer_images_while_it_runs(self):
        q, topic = self.probe, '/rk1/camera/good/image_half'

        def divide(**values):
            parameters = [Parameter(k, value=v).to_parameter_msg() for k, v in values.items()]
            return q.call(SetParameters, '/rk1/camera/good/good/set_parameters', parameters=parameters).results
        self.assertTrue(all(r.successful for r in divide(half_divider=2, raw_divider=3)))
        time.sleep(0.3)
        n, m = len(q.messages[topic]), len(q.messages['/rk1/camera/good/image_raw'])
        self.assertAlmostEqual(q.rate(topic, 3.0), 15, delta=1.5)
        frames = {stamp_ns(f): f.trigger_frame for f in q.messages['/rk1/camera/good/frame']}
        for name, first, divider in ((topic, n, 2), ('/rk1/camera/good/image_raw', m, 3)):
            numbers = [frames[stamp_ns(i)] for i in q.messages[name][first:-3]]
            self.assertGreater(len(numbers), 3)          # this probe loses many full size images
            self.assertTrue(all(i % divider == 0 for i in numbers), name)
        self.assertAlmostEqual(q.rate('/rk1/camera/good/frame'), 30, delta=2)         # the health monitor sees no fault
        self.assertFalse(divide(half_divider=0)[0].successful)
        self.assertTrue(all(r.successful for r in divide(half_divider=1, raw_divider=1)))
        time.sleep(0.3)
        self.assertAlmostEqual(q.rate(topic, 3.0), 30, delta=2)


@launch_testing.post_shutdown_test()
class TestExit(unittest.TestCase):
    def test_exit_code(self, proc_info, nodes):
        for n in nodes:
            launch_testing.asserts.assertExitCodes(proc_info, process=n)
