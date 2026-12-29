# SPDX-License-Identifier: Apache-2.0
"""rk1_hw/nav_node against a simulated RK-NAV on a pseudo terminal."""
import atexit
import math
import os
import shutil
import socket
import tempfile
import time
import unittest

import launch
import launch_ros.actions
import launch_testing.actions
import launch_testing.asserts
from diagnostic_msgs.msg import DiagnosticArray
from geometry_msgs.msg import TwistStamped
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
from rk1_msgs.msg import BoardStatus, CameraTrigger, GnssStatus, NavHealth, RecordingStatus, SerialData, TimeStatus
from rk1_msgs.srv import BoardParameter, SetTrigger
from sensor_msgs.msg import Imu, NavSatFix

from rk1_hw_sim import rk_proto as p
from rk1_hw_sim.boards import NavBoard
from rk1_hw_sim.testing import Probe, stamp_ns

DIR = tempfile.mkdtemp(prefix='rk1_nav_')
atexit.register(shutil.rmtree, DIR, True)
PORT = 20000 + os.getpid() % 20000


def generate_test_description():
    node = launch_ros.actions.Node(
        package='rk1_hw', executable='nav_node', output='screen',
        parameters=[{'device': f'{DIR}/rk_nav', 'silence_timeout': 1.0, 'reopen_after': 1.5, 'rmc_port': PORT,
                     'gyro_stddev': 0.001, 'accel_stddev': 0.01}])
    return launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()]), {'node': node}


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


class TestNavNode(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.edges = {}         # frame number -> time of the edge
        cls.board = NavBoard(f'{DIR}/rk_nav', on_trigger=cls.edges.__setitem__)
        cls.board.start_thread()
        cls.probe = q = Probe()
        # The nodes of this repository read IMU, fix and velocity with RELIABLE and a depth of 2.
        old = QoSProfile(depth=2, reliability=ReliabilityPolicy.RELIABLE)
        q.listen(Imu, '/rk1/nav/imu/data_raw', QoSProfile(depth=400, reliability=ReliabilityPolicy.RELIABLE))
        q.listen(NavSatFix, '/rk1/nav/fix', old)
        q.listen(TwistStamped, '/rk1/nav/velocity', old)
        q.listen(Imu, '/rk1/nav/heading')
        q.listen(GnssStatus, '/rk1/nav/status')
        q.listen(NavHealth, '/rk1/nav/health')
        q.listen(SerialData, '/rk1/nav/gnss_raw')
        q.listen(BoardStatus, '/rk1/nav/board')
        q.listen(TimeStatus, '/rk1/time/status')
        q.listen(CameraTrigger, '/rk1/camera/trigger')
        q.listen(DiagnosticArray, '/diagnostics')
        assert q.wait(lambda: q.last('/rk1/time/status') and q.last('/rk1/nav/imu/data_raw')), 'no data from the node'

    @classmethod
    def tearDownClass(cls):
        cls.probe.close()
        cls.board.stop()

    def diagnostic(self, name, condition, limit=6.0):
        def ok():
            return any(s.name.endswith(name) and condition(s) for a in self.probe.messages['/diagnostics'][-10:] for s in a.status)
        self.probe.messages['/diagnostics'].clear()
        self.assertTrue(self.probe.wait(ok, limit),
                        f'{name}: {[s.message for a in self.probe.messages["/diagnostics"] for s in a.status if s.name.endswith(name)]}')

    def test_01_rates_and_frames(self):
        q = self.probe
        n = {t: len(q.arrival[t]) for t in ('/rk1/nav/imu/data_raw', '/rk1/nav/fix', '/rk1/nav/velocity', '/rk1/nav/heading', '/rk1/camera/trigger')}
        t = time.monotonic()
        time.sleep(4.0)
        dt = time.monotonic() - t
        rate = {k: (len(q.arrival[k]) - v) / dt for k, v in n.items()}
        self.assertAlmostEqual(rate['/rk1/nav/imu/data_raw'], 200, delta=12)
        for k in ('/rk1/nav/fix', '/rk1/nav/velocity', '/rk1/nav/heading'):
            self.assertAlmostEqual(rate[k], 20, delta=2, msg=k)
        self.assertAlmostEqual(rate['/rk1/camera/trigger'], 30, delta=2)
        self.assertEqual(q.last('/rk1/nav/imu/data_raw').header.frame_id, 'imu_link')
        self.assertEqual(q.last('/rk1/nav/fix').header.frame_id, 'gps_link')
        self.assertEqual(q.last('/rk1/nav/velocity').header.frame_id, 'gps_link')
        self.assertEqual(q.last('/rk1/nav/heading').header.frame_id, 'rk1_kit_link')

    def test_02_values_agree(self):
        """Heading, velocity and yaw rate of the same drive on a circle must fit together."""
        q = self.probe
        q.messages['/rk1/nav/heading'].clear()
        q.messages['/rk1/nav/velocity'].clear()
        time.sleep(1.0)
        heading = {stamp_ns(m): m for m in q.messages['/rk1/nav/heading']}
        pairs = [(m, heading[stamp_ns(m)]) for m in q.messages['/rk1/nav/velocity'] if stamp_ns(m) in heading]
        self.assertGreater(len(pairs), 10)
        for v, h in pairs:
            course = math.atan2(v.twist.linear.y, v.twist.linear.x)
            self.assertAlmostEqual(math.remainder(course - yaw(h.orientation), 2 * math.pi), 0.0, delta=0.001)
        (_, a), (_, b) = pairs[0], pairs[-1]
        rate = math.remainder(yaw(b.orientation) - yaw(a.orientation), 2 * math.pi) / ((stamp_ns(b) - stamp_ns(a)) * 1e-9)
        imu = q.last('/rk1/nav/imu/data_raw')
        self.assertAlmostEqual(imu.angular_velocity.z, rate, delta=0.002)
        self.assertAlmostEqual(imu.linear_acceleration.z, 9.80665, places=4)
        self.assertEqual(imu.orientation_covariance[0], -1.0)
        self.assertAlmostEqual(imu.angular_velocity_covariance[0], 1e-6)
        f = q.last('/rk1/nav/fix')
        self.assertAlmostEqual(f.altitude, 565.0)
        self.assertEqual(f.position_covariance_type, NavSatFix.COVARIANCE_TYPE_KNOWN)
        s = q.wait_for('/rk1/nav/status', lambda m: m.heading_mode == GnssStatus.HEADING_FIXED)
        self.assertEqual((s.fix, s.satellites), (GnssStatus.RTK_FIXED, 24))

    def test_03_time(self):
        q = self.probe
        time.sleep(3.0)
        m = q.wait_for('/rk1/time/status')
        self.assertEqual((m.state, m.tai_minus_utc, m.utc_valid, m.leap_known), (TimeStatus.LOCKED, 37, True, True))
        self.assertEqual(m.header.stamp.nanosec, 0)     # the edge is the full second
        self.assertLess(abs(m.host_offset), 0.001 + m.host_offset_error)    # the simulated GNSS time is the clock of this computer
        # Position times are multiples of 50 ms in TAI and so in UTC.
        self.assertEqual({stamp_ns(f) % 50_000_000 for f in q.messages['/rk1/nav/fix'][-20:]}, {0})
        self.diagnostic('RK-NAV time', lambda s: s.level == b'\x00')

    def test_04_trigger(self):
        q = self.probe
        a = q.wait_for('/rk1/camera/trigger')
        time.sleep(1.0)
        t = [m for m in q.messages['/rk1/camera/trigger'] if m.frame >= a.frame]
        self.assertEqual([m.frame for m in t], list(range(a.frame, a.frame + len(t))))
        self.assertTrue(all(m.measured for m in t))
        for m in t:
            edge = (stamp_ns(m) - 80) % 10**9     # the simulated receiver sees the edge 80 ns late
            k = round(edge * 30 / 1e9)
            self.assertAlmostEqual(edge, k * 1e9 / 30, delta=2)
        r = q.call(SetTrigger, '/rk1/nav/set_trigger', enable=True, rate=10, width=0.001, phase=0.0)
        self.assertTrue(r.success, r.message)
        self.assertAlmostEqual(q.rate('/rk1/camera/trigger', 3.0), 10, delta=1.5)
        self.assertFalse(q.call(SetTrigger, '/rk1/nav/set_trigger', enable=True, rate=12, width=0.001, phase=0.0).success)
        self.assertFalse(q.call(SetTrigger, '/rk1/nav/set_trigger', enable=True, rate=30, width=1.0, phase=0.0).success)
        self.assertTrue(q.call(SetTrigger, '/rk1/nav/set_trigger', enable=True, rate=30, width=0.001, phase=0.0).success)

    def test_05_rmc_for_the_clock_service(self):
        c = socket.create_connection(('127.0.0.1', PORT))
        c.settimeout(5.0)
        data = b''
        while data.count(b'\n') < 6:
            data += c.recv(200)
            late = time.time() % 1.0
        c.close()
        lines = data.decode().split('\r\n')[:6]
        self.assertEqual({x[:16] for x in lines[1::2]}, {'$PRK1T,37,A,0,A*'})
        lines = lines[::2]
        for line in lines:
            f = line.split(',')
            self.assertEqual((f[0], f[2]), ('$GNRMC', 'A'))
        now = time.gmtime(time.time())
        self.assertEqual(lines[-1].split(',')[9], time.strftime('%d%m%y', now))
        self.assertEqual(int(lines[-1].split(',')[1][4:6]), now.tm_sec)
        self.assertLess(late, 0.1)    # ts2phc needs the sentence soon after the edge

    def test_06_corrections_reach_the_receiver_unchanged(self):
        q = self.probe
        out = q.node.create_publisher(SerialData, '/rk1/nav/corrections', 50)
        self.assertTrue(q.wait(lambda: out.get_subscription_count() == 1))
        self.board.rtcm.clear()
        want = bytearray()
        for n in (10, 240, 241, 1029):
            block = os.urandom(n)
            want += block
            out.publish(SerialData(data=block))
        self.assertTrue(q.wait(lambda: len(self.board.rtcm) >= len(want)))
        self.assertEqual(bytes(self.board.rtcm), bytes(want))
        self.assertTrue(q.wait_for('/rk1/nav/health', lambda m: m.corrections_flowing))

    def test_07_lost_and_damaged_frames(self):
        q = self.probe
        a = q.wait_for('/rk1/nav/board')
        self.board.damage = 20
        q.wait(lambda: self.board.damage == 0)
        self.board.drop = 30
        b = q.wait_for('/rk1/nav/board', lambda m: m.rx_lost >= a.rx_lost + 50)
        self.assertIsNotNone(b)
        self.assertEqual((b.rx_damaged - a.rx_damaged, b.rx_lost - a.rx_lost), (20, 50))
        for m in q.messages['/rk1/nav/imu/data_raw'][-200:]:     # nothing damaged came through
            self.assertAlmostEqual(m.linear_acceleration.z, 9.80665, places=4)
        self.assertAlmostEqual(q.rate('/rk1/nav/imu/data_raw', 2.0), 200, delta=15)

    def test_08_holdover_keeps_utc(self):
        q = self.probe
        self.board.set_time_state(p.TimeState.HOLDOVER)
        m = q.wait_for('/rk1/time/status', lambda m: m.state == TimeStatus.HOLDOVER)
        self.assertTrue(m.utc_valid)
        t = q.wait_for('/rk1/camera/trigger', lambda m: m.holdover)
        self.assertFalse(t.measured)
        self.assertLess(abs(time.time() - stamp_ns(t) * 1e-9), 0.2)
        self.diagnostic('RK-NAV time', lambda s: s.level == b'\x01' and 'holdover' in s.message)

    def test_09_free_run_uses_the_host_clock(self):
        q = self.probe
        self.board.set_time_state(p.TimeState.FREE_RUN)
        m = q.wait_for('/rk1/time/status', lambda m: m.state == TimeStatus.FREE_RUN)
        self.assertFalse(m.utc_valid)
        self.assertTrue(math.isnan(m.host_offset))
        time.sleep(2.0)
        for t in ('/rk1/nav/imu/data_raw', '/rk1/camera/trigger'):
            q.messages[t].clear()
            q.arrival[t].clear()
        time.sleep(1.0)
        # The board knows when an edge was. The arrival says little about the stamp, a busy computer can deliver 20 ms late.
        edges = [stamp_ns(m) * 1e-9 - self.edges[m.frame] for m in q.messages['/rk1/camera/trigger']]
        self.assertGreater(len(edges), 25)
        self.assertLess(max(map(abs, edges)), 0.004)
        late = sorted(a - stamp_ns(m) * 1e-9 for a, m in zip(q.arrival['/rk1/nav/imu/data_raw'], q.messages['/rk1/nav/imu/data_raw']))
        self.assertGreater(late[0], -0.004)
        self.assertLess(late[len(late) // 2], 0.1)
        self.diagnostic('RK-NAV time', lambda s: s.level == b'\x02')
        self.board.set_time_state(p.TimeState.LOCKED)
        self.diagnostic('RK-NAV time', lambda s: s.level == b'\x00')

    def test_10_unknown_leap_second(self):
        q = self.probe
        self.board.leap_known = False
        m = q.wait_for('/rk1/time/status', lambda m: not m.leap_known)
        self.assertEqual(m.tai_minus_utc, 37)
        self.assertLess(abs(time.time() - stamp_ns(q.wait_for('/rk1/nav/fix')) * 1e-9), 0.3)
        self.diagnostic('RK-NAV time', lambda s: s.level == b'\x01' and 'assumed' in s.message)
        self.board.leap_known = True

    def test_11_no_fix(self):
        q = self.probe
        self.board.fix = p.Fix.NO_FIX
        f = q.wait_for('/rk1/nav/fix', lambda m: m.status.status < 0)
        self.assertTrue(math.isnan(f.latitude))
        time.sleep(0.3)
        self.assertEqual(q.rate('/rk1/nav/velocity', 1.0), 0.0)
        self.assertEqual(q.rate('/rk1/nav/heading', 1.0), 0.0)
        self.diagnostic('RK-NAV GNSS', lambda s: s.level == b'\x02')
        self.board.fix = p.Fix.RTK_FIXED
        self.assertIsNotNone(q.wait_for('/rk1/nav/velocity'))

    def test_12_reconnect(self):
        q = self.probe
        before = q.wait_for('/rk1/nav/board')
        self.board.pty.unplug()
        self.diagnostic('RK-NAV link', lambda s: s.level == b'\x02')
        time.sleep(0.5)
        self.board.pty.plug()
        t = time.monotonic()
        self.assertIsNotNone(q.wait_for('/rk1/nav/imu/data_raw'))
        self.assertLess(time.monotonic() - t, 1.5)
        self.assertGreater(q.wait_for('/rk1/nav/board').reconnects, before.reconnects)
        self.diagnostic('RK-NAV link', lambda s: s.level == b'\x00')

    def test_13_firmware_with_another_schema(self):
        self.board.schema ^= 1
        self.board.info()
        self.diagnostic('RK-NAV link', lambda s: s.level == b'\x02' and 'another protocol.yaml' in s.message)
        self.board.schema ^= 1
        self.board.info()
        self.diagnostic('RK-NAV link', lambda s: s.level == b'\x00')

    def test_14_parameter(self):
        r = self.probe.call(BoardParameter, '/rk1/nav/parameter', id=0x0002, write=True, value=-250.0)
        self.assertEqual((r.success, r.value), (True, -250.0), r.message)

    def test_15_host_state(self):
        q, board = self.probe, self.board
        self.assertTrue(q.wait(lambda: board.host is not None))
        h = board.host
        self.assertEqual((h.state, h.flags, h.fan_request, h.module_temperature, h.module_power, h.vehicle_speed),
                         (1, 0, 255, 0x7fff, 0xffff, 0xffff))
        n = sum(t == 0x50 for t, _ in board.received)
        time.sleep(3.0)
        self.assertAlmostEqual(sum(t == 0x50 for t, _ in board.received) - n, 3, delta=1)
        # RECORDING only while the recorder says so and is alive.
        keep = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        rec = q.node.create_publisher(RecordingStatus, '/rk1/recording/status', keep)
        timer = q.node.create_timer(0.2, lambda: rec.publish(RecordingStatus(active=True)))
        self.assertTrue(q.wait(lambda: board.host.state == 2, 5.0))
        time.sleep(4.0)
        self.assertEqual(board.host.state, 2)
        rec_end = time.monotonic()
        q.node.destroy_timer(timer)
        self.assertTrue(q.wait(lambda: board.host.state == 1, 6.0))
        self.assertGreater(time.monotonic() - rec_end, 2.0)
        rec.publish(RecordingStatus(active=True))
        self.assertTrue(q.wait(lambda: board.host.state == 2, 5.0))
        rec.publish(RecordingStatus(active=False))
        self.assertTrue(q.wait(lambda: board.host.state == 1, 2.0))

    def test_16_the_node_ends_host_silent(self):
        """The board reports a silent host after a minute. The next HOST_STATE of the node clears it."""
        q, board = self.probe, self.board
        self.assertTrue(q.wait(lambda: board.host is not None))
        self.assertEqual(board.faults(), 0)
        board.host_time -= board.HOST_SILENT + board.HOST_ALIVE
        self.assertTrue(board.faults() & p.NavFaults.HOST_SILENT)
        self.assertTrue(q.wait(lambda: board.faults() == 0, 3.0))
        self.diagnostic('RK-NAV faults', lambda s: s.level == b'\x00')


@launch_testing.post_shutdown_test()
class TestExit(unittest.TestCase):
    def test_exit_code(self, proc_info, node):
        launch_testing.asserts.assertExitCodes(proc_info, process=node)
