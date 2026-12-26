# SPDX-License-Identifier: Apache-2.0
"""rk1_hw/power_node against a simulated RK-PWR on a pseudo terminal."""
import atexit
import math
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
from geometry_msgs.msg import TwistStamped
from rclpy.qos import DurabilityPolicy, QoSProfile
from rk1_msgs.msg import (BoardStatus, FaultStatus, KitEvent, KitHealth, PowerChannel, PowerChannels, PowerLimit, PowerRails, PowerState,
                          RecordingStatus, ShutdownRequest, ThermalStatus, TimeStatus)
from rk1_msgs.srv import BoardParameter, ClearFaults, ReadEventLog, SetOutput, Shutdown
from std_srvs.srv import SetBool

from rk1_hw_sim import rk_proto as p
from rk1_hw_sim.boards import PowerBoard
from rk1_hw_sim.testing import Probe, stamp_ns

DIR = tempfile.mkdtemp(prefix='rk1_power_')
atexit.register(shutil.rmtree, DIR, True)
KEEP = QoSProfile(depth=10, durability=DurabilityPolicy.TRANSIENT_LOCAL)


def generate_test_description():
    os.makedirs(f'{DIR}/hwmon/hwmon2')
    open(f'{DIR}/hwmon/hwmon2/name', 'w').write('pwm_tach\n')
    open(f'{DIR}/hwmon/hwmon2/rpm', 'w').write('3100\n')
    os.makedirs(f'{DIR}/thermal/thermal_zone3')
    open(f'{DIR}/thermal/thermal_zone3/type', 'w').write('tj-thermal\n')
    open(f'{DIR}/thermal/thermal_zone3/temp', 'w').write('61250\n')
    open(f'{DIR}/power1_input', 'w').write('48000000\n')
    open(f'{DIR}/in1_input', 'w').write('5000\n')
    open(f'{DIR}/curr1_input', 'w').write('2400\n')
    node = launch_ros.actions.Node(
        package='rk1_hw', executable='power_node', output='screen',
        parameters=[{
            'device': f'{DIR}/rk_pwr', 'module': 'T4000', 'silence_timeout': 1.0, 'reopen_after': 1.5,
            'thermal_root': f'{DIR}/thermal', 'inside_fan_root': f'{DIR}/hwmon', 'module_power_inputs': [f'{DIR}/power1_input', f'{DIR}/in1_input {DIR}/curr1_input'],
            'shutdown_grace': 4.0, 'poweroff_command': ['touch', f'{DIR}/off'],
            'limit_command': ['sh', '-c', f'echo "$0 $1" >> {DIR}/modes', '{mode}', '{watt}'],
            'limit_mode_watts': [40.0, 70.0], 'limit_mode_ids': [2, 1], 'normal_watt': 70.0,
        }])
    return launch.LaunchDescription([node, launch_testing.actions.ReadyToTest()]), {'node': node}


class TestPowerNode(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.board = PowerBoard(f'{DIR}/rk_pwr')
        cls.board.start_thread()
        cls.probe = Probe()
        q = cls.probe
        q.listen(PowerState, '/rk1/power/state', KEEP)
        q.listen(PowerRails, '/rk1/power/rails')
        q.listen(PowerChannels, '/rk1/power/channels', KEEP)
        q.listen(PowerLimit, '/rk1/power/limit', KEEP)
        q.listen(ThermalStatus, '/rk1/thermal')
        q.listen(BoardStatus, '/rk1/power/board')
        q.listen(FaultStatus, '/rk1/faults', KEEP)
        q.listen(KitEvent, '/rk1/events')
        q.listen(ShutdownRequest, '/rk1/power/shutdown_request', KEEP)
        q.listen(DiagnosticArray, '/diagnostics')
        assert q.wait(lambda: q.last('/rk1/power/state')), 'no data from the node'

    @classmethod
    def tearDownClass(cls):
        cls.probe.close()
        cls.board.stop()

    def host(self, condition, limit=5.0):
        self.assertTrue(self.probe.wait(lambda: self.board.host is not None and condition(self.board.host), limit), self.board.host)

    def diagnostic(self, name, condition, limit=6.0):
        def ok():
            for a in self.probe.messages['/diagnostics'][-10:]:
                for s in a.status:
                    if s.name.endswith(name) and condition(s):
                        return True
            return False
        self.probe.messages['/diagnostics'].clear()
        self.assertTrue(self.probe.wait(ok, limit), f'{name}: {[s.message for a in self.probe.messages["/diagnostics"] for s in a.status if s.name.endswith(name)]}')

    def test_01_telemetry(self):
        q = self.probe
        self.assertEqual(q.last('/rk1/power/state').state, PowerState.RUNNING)
        q.wait(lambda: q.last('/rk1/power/rails') and q.last('/rk1/thermal') and q.last('/rk1/power/board'))
        self.assertAlmostEqual(q.last('/rk1/power/rails').battery_voltage, 13.6, places=3)
        self.assertAlmostEqual(q.last('/rk1/thermal').phase_a, 61.2, places=3)
        self.assertTrue(math.isnan(q.last('/rk1/thermal').board))
        rates = {t: q.rate(t, 3.0) for t in ('/rk1/power/rails', '/rk1/power/state')}
        self.assertAlmostEqual(rates['/rk1/power/rails'], 5.0, delta=0.7)
        self.assertAlmostEqual(rates['/rk1/power/state'], 2.0, delta=0.7)
        b = q.wait_for('/rk1/power/board', lambda m: m.firmware)
        self.assertEqual((b.board, b.firmware, b.hardware_revision, b.reset_cause), ('RK-PWR', '0.1.2+0000051a', 'B', 'POWER'))
        self.assertTrue(b.schema_matches)

    def test_02_stamps_follow_the_host_clock(self):
        """RK-PWR has only its uptime. The stamps must still fit the host clock."""
        q = self.probe
        time.sleep(2.0)
        q.messages['/rk1/power/rails'].clear()
        q.arrival['/rk1/power/rails'].clear()
        q.wait(lambda: len(q.messages['/rk1/power/rails']) >= 10)
        late = [a - stamp_ns(m) * 1e-9 for a, m in zip(q.arrival['/rk1/power/rails'], q.messages['/rk1/power/rails'])]
        self.assertGreater(min(late), -0.001)
        self.assertLess(sorted(late)[len(late) // 2], 0.02)

    def test_03_host_state(self):
        self.host(lambda h: h.state == 1)
        self.assertEqual(self.board.host.module_type, p.ModuleType.T4000)
        self.host(lambda h: h.module_temperature == 6125)
        self.assertEqual(self.board.host.module_power, 600)    # 48 W and 12 W
        self.assertEqual(self.board.host.fan_request, 255)
        self.assertEqual(self.board.host.vehicle_speed, 0xffff)
        self.assertAlmostEqual(self.board.rx.damaged, 0)
        n = sum(t == 0x50 for t, _ in self.board.received)
        time.sleep(3.0)
        self.assertAlmostEqual(sum(t == 0x50 for t, _ in self.board.received) - n, 3, delta=1)

    def test_04_cameras_get_power_after_ready(self):
        self.assertEqual(self.board.outputs[p.Channel.CAMERA_A], p.ChannelStatus.ON)

    def test_05_inputs_of_the_host_state(self):
        q = self.probe
        speed = q.node.create_publisher(TwistStamped, '/rk1/nav/velocity', 10)
        clock = q.node.create_publisher(TimeStatus, '/rk1/time/status', 10)
        rec = q.node.create_publisher(RecordingStatus, '/rk1/recording/status', KEEP)
        health = q.node.create_publisher(KitHealth, '/rk1/health', 10)
        v = TwistStamped()
        v.twist.linear.x, v.twist.linear.y, v.twist.linear.z = 3.0, 4.0, 9.0
        t = TimeStatus(utc_valid=True, host_offset=0.0001)
        state = {'rec': True, 'level': KitHealth.OK}

        def feed():
            speed.publish(v)
            clock.publish(t)
            rec.publish(RecordingStatus(active=state['rec']))
            health.publish(KitHealth(level=state['level']))
        timer = q.node.create_timer(0.2, feed)
        try:
            self.host(lambda h: h.vehicle_speed == 500 and h.state == 2 and h.flags == p.HostFlags.TIME_LOCKED)
            self.assertTrue(q.call(SetBool, '/rk1/power/permit_motion', data=True).success)
            self.host(lambda h: h.flags & p.HostFlags.PERMIT_MOTION)
            state['level'] = KitHealth.ERROR
            self.host(lambda h: h.flags & p.HostFlags.HOST_FAULT and not h.flags & p.HostFlags.PERMIT_MOTION)
            t.host_offset, state['rec'] = 0.5, False
            self.host(lambda h: not h.flags & p.HostFlags.TIME_LOCKED and h.state == 1)
            q.call(SetBool, '/rk1/power/permit_motion', data=False)
        finally:
            q.node.destroy_timer(timer)
        self.host(lambda h: h.vehicle_speed == 0xffff)

    def test_06_outputs(self):
        q = self.probe
        r = q.call(SetOutput, '/rk1/power/set_output', channel='RADAR_2', action=SetOutput.Request.OFF)
        self.assertTrue(r.success, r.message)
        off = q.wait_for('/rk1/power/channels')
        c = {x.name: x for x in off.channels}
        self.assertEqual(c['RADAR_2'].status, PowerChannel.OFF)
        self.assertEqual(len(off.channels), 14)
        self.assertTrue(q.call(SetOutput, '/rk1/power/set_output', channel='RADAR_2', action=SetOutput.Request.ON).success)
        for name in ('CARRIER', 'FAN_0', 'nonsense'):
            self.assertFalse(q.call(SetOutput, '/rk1/power/set_output', channel=name, action=0).success, name)
        self.assertEqual(self.board.outputs[p.Channel.CARRIER], p.ChannelStatus.ON)
        self.board.outputs[p.Channel.RADAR_1] = p.ChannelStatus.TRIPPED
        self.diagnostic('RK-PWR outputs', lambda s: s.level == b'\x02' and 'RADAR_1 TRIPPED' in s.message)
        self.assertTrue(q.call(SetOutput, '/rk1/power/set_output', channel='RADAR_1', action=SetOutput.Request.CLEAR_TRIP).success)
        self.diagnostic('RK-PWR outputs', lambda s: s.level == b'\x00')

    def test_07_lost_answer_is_asked_again(self):
        self.board.drop_acks = 2
        before = sum(isinstance(m, p.ChannelSet) for _, m in self.board.received)
        r = self.probe.call(SetOutput, '/rk1/power/set_output', channel='RADAR_0', action=SetOutput.Request.ON)
        self.assertTrue(r.success, r.message)
        self.assertEqual(sum(isinstance(m, p.ChannelSet) for _, m in self.board.received) - before, 3)

    def test_08_faults_and_events(self):
        q = self.probe
        self.board.set_fault(p.PowerFaults.FAN_1)
        self.board.event(256 + 18, source=1, severity=3)
        m = q.wait_for('/rk1/events', lambda m: m.code == 274, 3.0) or q.last('/rk1/events')
        self.assertEqual((m.name, m.severity, m.replay, m.stamp_known), ('FAULT_SET FAN_1', 3, False, True))
        self.assertTrue(q.wait(lambda: q.last('/rk1/faults').active == ['FAN_1']))
        self.diagnostic('RK-PWR faults', lambda s: s.level == b'\x02' and s.message == 'FAN_1')
        self.board.set_fault(p.PowerFaults.FAN_1, False)
        self.assertTrue(q.wait(lambda: not q.last('/rk1/faults').active and q.last('/rk1/faults').latched == ['FAN_1']))
        self.assertTrue(q.call(ClearFaults, '/rk1/power/clear_faults').success)
        self.assertTrue(q.wait(lambda: not q.last('/rk1/faults').latched))
        self.assertTrue(q.call(ReadEventLog, '/rk1/power/read_event_log').success)
        self.assertIsNotNone(q.wait_for('/rk1/events', lambda m: m.replay, 3.0) or
                             next((m for m in q.messages['/rk1/events'] if m.replay and not m.stamp_known), None))

    def test_09_parameters(self):
        q, name = self.probe, '/rk1/power/parameter'
        r = q.call(BoardParameter, name, id=0x0101)
        self.assertEqual((r.success, r.value, r.stored), (True, 60.0, True), r.message)
        r = q.call(BoardParameter, name, id=0x0101, write=True, value=120.0)
        self.assertEqual((r.success, r.value, r.stored), (True, 120.0, False), r.message)
        r = q.call(BoardParameter, name, id=0x0101, write=True, value=99999.0)
        self.assertEqual((r.success, r.message), (False, 'value out of range'))
        self.assertFalse(q.call(BoardParameter, name, id=0x0101, write=True, value=1.5).success)
        self.assertFalse(q.call(BoardParameter, name, id=0x0001).success)    # belongs to RK-NAV
        r = q.call(BoardParameter, name, id=0x0120, write=True, value=1.125, store=True)
        self.assertEqual((r.success, r.value, r.stored), (True, 1.125, True), r.message)

    def test_10_power_limit(self):
        q = self.probe
        self.board.set_limit(p.LimitRequest.REDUCE, p.PowerReason.OVER_TEMPERATURE, 45.0)
        self.assertTrue(q.wait(lambda: q.last('/rk1/power/limit').request == PowerLimit.REDUCE))
        self.assertAlmostEqual(q.last('/rk1/power/limit').module_power, 45.0, places=3)
        self.assertTrue(q.wait(lambda: os.path.exists(f'{DIR}/modes') and open(f'{DIR}/modes').read() == '2 40\n'))
        self.diagnostic('RK-PWR power', lambda s: s.level == b'\x01' and 'module limited to 45 W' in s.message)
        self.board.set_limit(p.LimitRequest.NORMAL)
        self.assertTrue(q.wait(lambda: open(f'{DIR}/modes').read() == '2 40\n1 70\n'), open(f'{DIR}/modes').read())

    def test_11_damaged_and_lost_frames(self):
        q = self.probe
        a = q.wait_for('/rk1/power/board')
        self.board.damage = 3
        self.assertTrue(q.wait(lambda: self.board.damage == 0))
        self.board.drop = 4
        b = q.wait_for('/rk1/power/board', lambda m: m.rx_lost >= a.rx_lost + 7)
        self.assertIsNotNone(b)
        self.assertEqual(b.rx_damaged - a.rx_damaged, 3)
        self.assertEqual(b.rx_lost - a.rx_lost, 7)
        self.diagnostic('RK-PWR link', lambda s: s.level == b'\x00')

    def test_12_reconnect_and_restart(self):
        q = self.probe
        before = q.wait_for('/rk1/power/board')
        self.board.pty.unplug()
        self.diagnostic('RK-PWR link', lambda s: s.level == b'\x02' and 'not connected' in s.message)
        self.assertFalse(q.call(ClearFaults, '/rk1/power/clear_faults').success)
        time.sleep(0.5)
        self.board.restart()
        self.board.rx = p.Receiver()
        self.board.pty.plug()
        b = q.wait_for('/rk1/power/board', lambda m: m.firmware and m.board_restarts > before.board_restarts)
        self.assertIsNotNone(b)
        self.assertGreater(b.reconnects, before.reconnects)
        self.assertTrue(q.call(ClearFaults, '/rk1/power/clear_faults').success)
        time.sleep(1.5)
        m = q.wait_for('/rk1/power/rails')
        self.assertLess(abs(time.time() - stamp_ns(m) * 1e-9), 0.3)

    def test_13_silent_board(self):
        self.board.silent = True
        self.diagnostic('RK-PWR link', lambda s: s.level == b'\x02' and 'no frames' in s.message)
        self.board.silent = False
        self.diagnostic('RK-PWR link', lambda s: s.level == b'\x00')

    def test_14_inside_fan(self):
        self.diagnostic('inside fan', lambda s: s.level == b'\x00')
        with open(f'{DIR}/hwmon/hwmon2/rpm', 'w') as f:
            f.write('0\n')
        self.diagnostic('inside fan', lambda s: s.level == b'\x01' and 'stands still' in s.message)

    def test_15_stop_loop_and_service_hold(self):
        q = self.probe
        for loop, closed, seen, text in ((False, 0, PowerState.INPUT_LOOP_SEEN, 'open'), (True, PowerState.INPUT_LOOP_CLOSED, PowerState.INPUT_LOOP_SEEN, 'closed')):
            self.board.loop = loop
            mask = PowerState.INPUT_LOOP_CLOSED | PowerState.INPUT_LOOP_SEEN
            self.assertIsNotNone(q.wait_for('/rk1/power/state', lambda m: m.inputs & mask == closed | seen))
            self.diagnostic('power', lambda s: any(v.key == 'stop loop' and v.value == text for v in s.values))
        self.assertTrue(q.wait(lambda: {'STOP_PRESSED', 'STOP_RELEASED'} <= {m.name for m in q.messages['/rk1/events']}))
        self.board.hold_end = time.monotonic() + 7000
        self.board.set_state(p.PowerState.SERVICE_HOLD, p.PowerReason.SERVICE_HOLD)
        m = q.wait_for('/rk1/power/state', lambda m: m.state == PowerState.SERVICE_HOLD)
        self.assertEqual((m.state_name, m.reason_name), ('SERVICE_HOLD', 'SERVICE_HOLD'))
        self.assertAlmostEqual(m.seconds_to_off, 7000, delta=5)
        self.diagnostic('power', lambda s: s.level == b'\x01' and s.message == 'SERVICE_HOLD')
        self.board.hold_end = None
        self.board.set_state(p.PowerState.RUNNING, p.PowerReason.PWR_EN_HIGH)

    def test_20_stop_is_cancelled_when_the_ignition_returns(self):
        """The reaction of the node to a board that says RUNNING again. RK-PWR does not do this when the ignition
        returns: it ends the stop, stays off for 10 s and starts again."""
        q = self.probe
        rec = q.node.create_publisher(RecordingStatus, '/rk1/recording/status', KEEP)
        timer = q.node.create_timer(0.2, lambda: rec.publish(RecordingStatus(active=True)))
        self.host(lambda h: h.state == 2)
        self.board.set_state(p.PowerState.STOPPING, p.PowerReason.IGNITION_OFF, 60)
        m = q.wait_for('/rk1/power/shutdown_request', lambda m: m.active)
        self.assertIn('IGNITION_OFF', m.reason)
        self.assertAlmostEqual(m.seconds, 4.0, delta=0.3)
        self.host(lambda h: h.state == HOST_STOPPING)
        self.board.set_state(p.PowerState.RUNNING, p.PowerReason.IGNITION_ON)
        self.assertIsNotNone(q.wait_for('/rk1/power/shutdown_request', lambda m: not m.active))
        q.node.destroy_timer(timer)
        self.assertEqual(self.board.shutdowns, [])
        self.assertFalse(os.path.exists(f'{DIR}/off'))
        self.host(lambda h: h.state in (1, 2))

    def test_21_stop_of_a_limit(self):
        """Both fans stand still. RK-PWR stays in RUNNING for another 30 s, that must not cancel the stop."""
        q = self.probe
        rec = q.node.create_publisher(RecordingStatus, '/rk1/recording/status', KEEP)
        timer = q.node.create_timer(0.2, lambda: rec.publish(RecordingStatus(active=True)))
        self.host(lambda h: h.state == 2)
        q.messages['/rk1/power/shutdown_request'].clear()
        self.board.set_limit(p.LimitRequest.SHUT_DOWN, p.PowerReason.FANS_STOPPED, 40.0)
        self.assertTrue(q.wait(lambda: q.messages['/rk1/power/shutdown_request']))
        self.assertIn('FANS_STOPPED', q.last('/rk1/power/shutdown_request').reason)
        time.sleep(2.2)         # four PWR_STATE with RUNNING
        self.assertEqual([m.active for m in q.messages['/rk1/power/shutdown_request']], [True])
        self.assertEqual(self.board.state, p.PowerState.RUNNING)
        self.host(lambda h: h.state == HOST_STOPPING)
        self.board.set_limit(p.LimitRequest.REDUCE, p.PowerReason.FANS_STOPPED, 60.0)     # the car drives again
        self.assertTrue(q.wait(lambda: not q.last('/rk1/power/shutdown_request').active))
        self.host(lambda h: h.state == 2)
        q.node.destroy_timer(timer)
        self.board.set_limit(p.LimitRequest.NORMAL)
        self.assertEqual(self.board.shutdowns, [])
        self.assertFalse(os.path.exists(f'{DIR}/off'))

    def test_22_orderly_stop(self):
        """The recorder needs 2 s to close its files. Only after that RK-PWR and the operating system are told."""
        q = self.probe
        rec = q.node.create_publisher(RecordingStatus, '/rk1/recording/status', KEEP)
        state = {'active': True, 'end': None}
        q.node.create_timer(0.1, lambda: rec.publish(RecordingStatus(active=state['active'])))
        self.host(lambda h: h.state == 2)
        self.board.set_limit(p.LimitRequest.SHUT_DOWN, p.PowerReason.FANS_STOPPED, 40.0)      # the state stays RUNNING
        self.assertIsNotNone(q.wait_for('/rk1/power/shutdown_request', lambda m: m.active))
        time.sleep(2.0)
        self.assertEqual(self.board.shutdowns, [])
        state['active'] = False
        self.assertTrue(q.wait(lambda: self.board.shutdowns), 'no SHUTDOWN')
        self.assertEqual((self.board.shutdowns[0].action, self.board.shutdowns[0].timeout), (p.ShutdownAction.POWER_OFF, 60))
        self.assertTrue(q.wait(lambda: os.path.exists(f'{DIR}/off')), 'poweroff_command did not run')
        self.assertFalse(q.call(Shutdown, '/rk1/power/shutdown', action=Shutdown.Request.CANCEL).success)
        self.assertEqual(self.board.host.state, HOST_STOPPING)
        self.assertEqual(len(self.board.shutdowns), 1)


HOST_STOPPING = 3


@launch_testing.post_shutdown_test()
class TestExit(unittest.TestCase):
    def test_exit_code(self, proc_info, node):
        launch_testing.asserts.assertExitCodes(proc_info, process=node)
