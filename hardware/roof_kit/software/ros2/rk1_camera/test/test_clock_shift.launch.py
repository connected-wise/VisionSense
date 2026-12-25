# SPDX-License-Identifier: Apache-2.0
"""Images keep the right trigger when the host clock does not follow GNSS, and faults of the trigger are named.

Each kit has a simulated RK-NAV, a nav_node and a camera node. The simulated camera starts its frames on the real edges.
"""
import atexit
import shutil
import tempfile
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
from diagnostic_msgs.msg import DiagnosticArray
from rk1_msgs.msg import CameraFrame, CameraTrigger, TimeStatus

from rk1_hw_sim import rk_proto as p
from rk1_hw_sim.boards import NavBoard
from rk1_hw_sim.testing import Probe, stamp_ns

DIR = tempfile.mkdtemp(prefix='rk1_shift_')
atexit.register(shutil.rmtree, DIR, True)
PERIOD = 1 / 30
# GNSS time minus the clock of this computer, in s. One period is the case where a wrong rule finds a wrong edge
# in every frame and nobody sees it.
SHIFT = {'near': 0.02, 'period': PERIOD, 'hour': -3600.004, 'late': 0.5 * PERIOD}
FREE = {'free', 'open'}                       # the camera runs on its own clock, 8 ms beside the edge


def generate_test_description():
    nodes = []
    for name in (*SHIFT, *FREE):
        nodes.append(launch_ros.actions.Node(
            package='rk1_hw', executable='nav_node', namespace=f'/{name}', output='screen',
            parameters=[{'device': f'{DIR}/{name}', 'rmc_port': -1}]))
        nodes.append(launch_ros.actions.Node(
            package='rk1_camera', executable='camera_node', name=f'camera_{name}', namespace=f'/{name}', output='screen',
            parameters=[{'source': 'sim', 'width': 320, 'height': 256, 'trigger_topic': f'/{name}/camera/trigger', 'require_trigger': name != 'open',
                         'sim.sensor_delay': 0.008 if name in FREE else -SHIFT[name] % PERIOD}]))
    return launch.LaunchDescription([*nodes, launch_testing.actions.ReadyToTest()]), {'nodes': nodes}


class Truth:
    """Time of every edge on the clock of this computer, noted by the simulated board."""

    def __init__(self, shift):
        self.shift, self.edges = shift, {}

    def __call__(self, frame, _):
        second, rest = divmod(time.time() + self.shift, 1.0)
        self.edges[frame] = second + rest // PERIOD * PERIOD - self.shift


class TestClockShift(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.truth = {n: Truth(SHIFT.get(n, 0.0)) for n in (*SHIFT, *FREE)}
        cls.board = {n: NavBoard(f'{DIR}/{n}', on_trigger=t, shift=t.shift, state=p.TimeState.FREE_RUN if n == 'late' else p.TimeState.LOCKED)
                     for n, t in cls.truth.items()}
        cls.probe = q = Probe()
        for n, b in cls.board.items():
            b.start_thread()
            q.listen(CameraFrame, f'/{n}/frame')
            q.listen(CameraTrigger, f'/{n}/camera/trigger')
            q.listen(TimeStatus, f'/{n}/time/status')
        q.listen(DiagnosticArray, '/diagnostics')
        assert q.wait(lambda: all(q.last(f'/{n}/frame') for n in (*SHIFT, 'open')), 20), 'no frames'
        time.sleep(3.0)

    @classmethod
    def tearDownClass(cls):
        cls.probe.close()
        for b in cls.board.values():
            b.stop()

    def frames(self, name, seconds):
        q = self.probe
        q.messages[f'/{name}/frame'].clear()
        time.sleep(seconds)
        return list(q.messages[f'/{name}/frame'])

    def check(self, name, frames, seconds):
        self.assertAlmostEqual(len(frames) / seconds, 30, delta=2, msg=name)
        for m in frames:
            self.assertEqual(m.time_base, CameraTrigger.TIME_HOST, name)
            # Half of the round trip on the serial line is the error of the board clock on this computer.
            self.assertAlmostEqual(stamp_ns(m) * 1e-9, self.truth[name].edges[m.trigger_frame], delta=0.004, msg=name)

    def diagnostic(self, name, condition, limit=8.0):
        def seen():
            return [s for a in self.probe.messages['/diagnostics'] for s in a.status if s.name.startswith(f'camera_{name}:')]
        self.probe.messages['/diagnostics'].clear()
        self.assertTrue(self.probe.wait(lambda: any(condition(s) for s in seen()), limit), [(s.name, s.message) for s in seen()])

    def test_1_wrong_host_clock(self):
        for name in ('near', 'period', 'hour'):
            status = self.probe.wait_for(f'/{name}/time/status')
            self.assertFalse(status.stamps_are_gnss)
            self.assertAlmostEqual(status.host_offset, -SHIFT[name], delta=0.005)
            self.check(name, self.frames(name, 3.0), 3.0)
        self.diagnostic('near', lambda s: s.level == b'\x01' and 'follow the host clock' in s.message)

    def test_2_late_fix(self):
        """The GNSS time comes long after the start. The images go on, with the time base that they had."""
        n = 'late'
        self.check(n, self.frames(n, 2.0), 2.0)
        self.probe.messages[f'/{n}/frame'].clear()
        self.board[n].set_time_state(p.TimeState.LOCKED)
        frames = self.frames(n, 6.0)
        self.check(n, frames, 6.0)
        # The edges between the change of the board clock and the next answer to TIME_REQ have no time.
        self.assertLessEqual(frames[-1].trigger_frame - frames[0].trigger_frame + 1 - len(frames), 3)
        self.assertEqual(self.probe.last(f'/{n}/time/status').state, TimeStatus.LOCKED)

    def test_3_camera_that_does_not_follow(self):
        self.assertEqual(self.frames('free', 2.0), [])
        self.diagnostic('free', lambda s: s.level == b'\x02' and 'does not follow the trigger' in s.message)

    def test_4_camera_without_trigger_input(self):
        frames = self.frames('open', 3.0)
        self.assertAlmostEqual(len(frames) / 3.0, 30, delta=2)
        for m in frames:
            self.assertEqual((m.stamp_source, m.time_base), (CameraFrame.STAMP_CAPTURE_CLOCK, CameraTrigger.TIME_HOST))
            self.assertAlmostEqual((stamp_ns(m) * 1e-9) % 1.0 % PERIOD, 0.008, delta=0.003)
        self.diagnostic('open', lambda s: s.level == b'\x01' and 'on its own clock' in s.message)

    def test_5_gnss_base_with_a_good_host_clock(self):
        self.assertTrue(self.probe.wait_for('/open/time/status').stamps_are_gnss)
        self.assertEqual(self.probe.wait_for('/open/camera/trigger').time_base, CameraTrigger.TIME_GNSS)


@launch_testing.post_shutdown_test()
class TestExit(unittest.TestCase):
    def test_exit_code(self, proc_info, nodes):
        for n in nodes:
            launch_testing.asserts.assertExitCodes(proc_info, process=n)
