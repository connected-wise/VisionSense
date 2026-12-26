#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""rk1-powerd against a simulated RK-PWR on a pseudo terminal. Needs no kit."""
import configparser
import importlib.machinery
import importlib.util
import json
import os
import pty
import select
import subprocess
import sys
import tempfile
import threading
import time
import tty
import unittest

HERE = os.path.dirname(os.path.abspath(__file__))
LIB = os.path.join(HERE, '..', 'root', 'usr', 'lib', 'rk1')
sys.dont_write_bytecode = True
sys.path.insert(0, os.path.join(HERE, '..', '..', '..', '..', 'firmware', 'protocol', 'python'))
import rk_proto as p  # noqa: E402

loader = importlib.machinery.SourceFileLoader('rk1_powerd', os.path.join(LIB, 'rk1-powerd'))
powerd = importlib.util.module_from_spec(importlib.util.spec_from_loader('rk1_powerd', loader))
loader.exec_module(powerd)
HOST_STATE = p.MESSAGES[0x50]
STARTING, READY, RECORDING, STOPPING = range(4)


class Line(threading.Thread):
    """One end of a serial line that keeps every frame it gets."""

    def __init__(self, fd, answer=None):
        super().__init__(daemon=True)
        self.fd, self.answer, self.rx, self.got, self.seq, self.go = fd, answer, p.Receiver(), [], 0, True
        self.start()

    def run(self):
        while self.go:
            if select.select([self.fd], [], [], 0.02)[0]:
                try:
                    data = os.read(self.fd, 4096)
                except OSError:
                    time.sleep(0.01)
                    continue
                for f in self.rx.push(data):
                    self.got.append((time.monotonic(), f))
                    if self.answer:
                        self.answer(f)

    def send(self, m, seq=None):
        if seq is None:
            seq, self.seq = self.seq, self.seq + 1
        os.write(self.fd, p.Frame(m.ID, seq, 0, m.pack()).wire())

    def messages(self, kind, since=0.0):
        return [f.message() for t, f in self.got if f.type == kind and t >= since]

    def close(self):
        self.go = False
        self.join()
        os.close(self.fd)


class FakeSystem:
    def __init__(self):
        self.calls, self.up, self.good, self.slow, self.records = [], True, False, 0.0, None
        self.kind, self.drive, self.watt, self.reports, self.set = p.ModuleType.T4000, 45.0, 43.2, [], None

    def module(self):
        return self.kind

    def temperature(self):
        return 51.25

    def power(self):
        return self.watt

    def drive_temperature(self):
        return self.drive

    def report(self, rule, limit, power):
        self.reports.append((limit, rule.recording))

    def mode(self):
        return self.set

    def started(self):
        return self.up

    def stopping_for_good(self):
        return self.good

    def power_off(self):
        self.calls.append(('off', time.monotonic()))

    def modes(self):
        return [(40, 2), (70, 1)] if self.kind == p.ModuleType.T4000 else [(70, 3), (90, 2), (100, 4), (120, 1)]

    def set_mode(self, mode):
        time.sleep(self.slow)
        self.calls.append(('mode', mode))
        self.set = mode
        return True

    def recording(self, on):
        self.records = on


def until(condition, limit=3.0):
    end = time.monotonic() + limit
    while time.monotonic() < end:
        if condition():
            return True
        time.sleep(0.01)
    return False


class PowerDaemon(unittest.TestCase):
    grace = '1.0'

    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        master, slave = pty.openpty()
        tty.setraw(slave)
        self.slave = slave
        self.deaf, self.refuse = 0, False       # so many commands get no answer, the others get a refusal
        self.commands = []
        self.board = Line(master, self.answer)
        conf = configparser.ConfigParser()
        conf.read(os.path.join(LIB, '..', '..', '..', 'etc', 'rk1', 'host.conf'))
        conf['power'].update({'device': os.ttyname(slave), 'link': f'{self.dir.name}/rk_pwr', 'client_grace': self.grace})
        self.sys, self.conf = FakeSystem(), dict(conf['power'])
        self.d = powerd.Daemon(conf['power'], self.sys, conf['heat'])
        self.thread = threading.Thread(target=self.d.run, daemon=True)
        self.client = None

    def begin(self):
        self.thread.start()
        self.assertTrue(until(lambda: self.board.messages(0x50)))

    def answer(self, f):
        if p.MESSAGES[f.type].ACK:
            self.commands.append((f.type, f.seq))
            if self.deaf:
                self.deaf -= 1
            else:
                self.board.send(p.Ack(acked_type=f.type, result=p.Result.NOT_NOW if self.refuse else 0, acked_seq=f.seq))

    def open_client(self):
        fd = os.open(f'{self.dir.name}/rk_pwr', os.O_RDWR | os.O_NOCTTY)
        self.client = Line(fd)
        self.assertTrue(until(lambda: self.d.has_client))

    def tearDown(self):
        self.d.running = False
        self.thread.join(5)
        self.assertFalse(self.thread.is_alive())
        for line in (self.client, self.board):
            if line:
                line.close()
        os.close(self.slave)
        self.dir.cleanup()

    def off(self):
        return [c for c in self.sys.calls if c[0] == 'off']

    def test_heartbeat_without_client(self):
        self.sys.up = False
        self.begin()
        time.sleep(1.2)
        self.sys.up = True
        self.assertTrue(until(lambda: self.board.messages(0x50)[-1].state == READY))
        m = self.board.messages(0x50)
        self.assertEqual(m[0].state, STARTING)
        self.assertEqual((m[-1].module_type, m[-1].module_temperature, m[-1].module_power), (1, 5125, 432))
        self.assertEqual((m[-1].fan_request, m[-1].vehicle_speed), (255, 0xffff))
        self.assertLessEqual(len(m), 4)

    def test_client_takes_over_and_leaves(self):
        self.begin()
        self.open_client()
        for _ in range(4):
            self.client.send(HOST_STATE(state=RECORDING, module_temperature=0x7fff, module_power=0xffff, vehicle_speed=77))
            time.sleep(1.0)
        last = [m for m in self.board.messages(0x50, time.monotonic() - 2.5)]
        self.assertTrue(last and all(m.state == RECORDING and m.vehicle_speed == 77 for m in last))
        self.assertEqual((last[-1].module_type, last[-1].module_temperature), (1, 5125))
        self.client.close()
        self.client = None
        self.assertTrue(until(lambda: self.board.messages(0x50)[-1].state == READY, 6))
        self.assertEqual(self.board.rx.lost, 0)

    def test_command_of_client(self):
        self.deaf = 1
        self.begin()
        self.open_client()
        set_ = p.ChannelSet(channel=5, action=1)
        self.client.send(set_, 4711)
        self.assertTrue(until(lambda: self.commands))
        self.assertFalse(self.client.messages(p.Ack.ID))
        self.client.send(set_, 4711)            # repeat keeps the number, also towards the board
        self.assertTrue(until(lambda: self.client.messages(p.Ack.ID)))
        ack = self.client.messages(p.Ack.ID)[0]
        self.assertEqual((ack.acked_type, ack.acked_seq, ack.result), (0x51, 4711, 0))
        self.assertEqual(self.commands[0], self.commands[1])
        self.assertNotEqual(self.commands[0][1], 4711)

    def test_loss_stays_visible(self):
        self.begin()
        self.open_client()
        self.board.send(p.Heartbeat())
        self.board.send(p.Ack(acked_type=0x51, acked_seq=9))     # nobody asked, not forwarded
        self.board.send(p.Heartbeat())
        self.board.seq += 2                                     # two frames lost on the line
        self.board.send(p.Heartbeat())
        self.assertTrue(until(lambda: len(self.client.messages(p.Heartbeat.ID)) == 3))
        self.assertEqual(self.client.rx.lost, 2)

    def test_limits(self):
        self.begin()
        self.assertTrue(until(lambda: self.sys.calls == [('mode', 1)]))
        for watt, want in ((860, 1), (550, 2), (200, 2)):
            self.board.send(p.PwrLimit(request=1, module_power=watt))
            self.assertTrue(until(lambda: self.d.limit == min(70, watt / 10)))
            time.sleep(0.15)
            self.assertEqual(self.sys.calls[-1], ('mode', want))
        self.assertTrue(until(lambda: self.board.messages(0x50)[-1].flags & 2))      # 40 W is above 20 W: fault
        self.board.send(p.PwrLimit(request=0, module_power=0xffff))
        self.assertTrue(until(lambda: self.sys.calls[-1] == ('mode', 1)))
        self.assertTrue(until(lambda: not self.board.messages(0x50)[-1].flags & 2))
        self.assertFalse(self.off())

    def test_t5000_stays_at_100_watt(self):
        """Whatever RK-PWR sends, and also if host.conf has no value or a higher one."""
        def limit(power, board=None):
            conf = configparser.ConfigParser()
            conf.read_dict({'power': {**{k: v for k, v in self.conf.items() if not k.startswith('normal')}, 'link': f'{self.dir.name}/other', **power}})
            system = FakeSystem()
            system.kind = p.ModuleType.T5000
            d = powerd.Daemon(conf['power'], system)
            if board:
                d.on_limit(board, 0.0)
            d.check_heat(1.0)
            d.share.close()
            return d.limit, d.mode
        self.assertEqual(limit({}), (100, (100, 4)))
        self.assertEqual(limit({'normal_watt_t5000': '120'}, p.PwrLimit(request=0, module_power=1000)), (100, (100, 4)))
        self.assertEqual(limit({'normal_watt_t5000': '90'}, p.PwrLimit(request=0, module_power=1000)), (90, (90, 2)))
        self.assertEqual(limit({'normal_watt_t5000': '120'}, p.PwrLimit(request=0, module_power=0xffff)), (120, (120, 1)))
        self.begin()

    def test_mistakes_in_the_file(self):
        """No file, a wrong name, a wrong value: the service runs with the built-in values and the mistake is in the heat report.
        RK-PWR starts a module without HOST_STATE again and again, so an exit would cost the kit its power."""
        self.addCleanup(powerd.POWER.update, dict(powerd.POWER))
        powerd.POWER['link'] = f'{self.dir.name}/other'
        here = {'device': self.conf['device']}
        for power, heat, name, limit in (({}, {}, None, 100), ({}, {'drive_stop': '82 degC'}, 'drive_stop', 100), ({}, {'drive_hihg': '70'}, 'drive_hihg', 100),
                                         ({'normal_watt_t5000': '90 W'}, {}, 'normal_watt_t5000', 100), ({'shutdown_timeout': 'long'}, {}, 'shutdown_timeout', 100),
                                         ({'client_grace': ''}, {}, 'client_grace', 100), ({'ready_without_ros': 'maybe'}, {}, 'ready_without_ros', 100),
                                         ({'normal_wat_t5000': '80'}, {}, 'normal_wat_t5000', 100), ({'link': '/none/rk_pwr'}, {}, '/none/rk_pwr', 100)):
            system = FakeSystem()
            system.kind = p.ModuleType.T5000
            d = powerd.Daemon({**here, **power}, system, heat, ['no file'] if name is None else [])
            d.step()
            self.assertEqual((d.timeout, d.grace, d.ready_alone, d.limit, d.share.link), (60, 40.0, True, limit, powerd.POWER['link']))
            self.assertEqual(len(d.heat.mistakes), 1, d.heat.mistakes)
            self.assertIn(name or 'no file', d.heat.mistakes[0])
            d.share.close()
            d.port.close()
        self.begin()

    def test_program_without_a_file(self):
        """The real program with a missing file and with a broken one. It must not end, and it must say HOST_STATE."""
        self.d.running = False          # the thread of the other tests must not send
        code = ('import importlib.machinery, importlib.util, sys\n'
                'l = importlib.machinery.SourceFileLoader("d", sys.argv[1]); m = importlib.util.module_from_spec(importlib.util.spec_from_loader("d", l))\n'
                'l.exec_module(m); m.POWER.update(device=sys.argv[2], link=sys.argv[3] + "/link"); m.RUN = sys.argv[3]\n'
                'sys.argv = ["rk1-powerd", "--config", sys.argv[4]]; m.main()\n')
        self.thread.start()
        for name, text in (('none', None), ('broken', '[heat\ndrive_stop = 82 degC\n')):
            path = f'{self.dir.name}/{name}'
            if text:
                with open(path, 'w', encoding='ascii') as f:
                    f.write(text)
            before, folder = len(self.board.messages(0x50)), f'{self.dir.name}/run_{name}'
            os.mkdir(folder)
            child = subprocess.Popen([sys.executable, '-B', '-c', code, os.path.join(LIB, 'rk1-powerd'), self.conf['device'], folder, path],
                                     stderr=subprocess.PIPE, text=True, env={**os.environ, 'PYTHONPATH': os.pathsep.join(sys.path)})
            try:
                self.assertTrue(until(lambda n=before: len(self.board.messages(0x50)) >= n + 2, 8), child.poll())
                self.assertIsNone(child.poll())
                with open(f'{folder}/heat', encoding='ascii') as f:
                    self.assertIn(path, json.load(f)['mistakes'][0])
            finally:
                child.terminate()
                self.assertIn(path, child.communicate(timeout=8)[1])
            self.assertEqual(child.returncode, 0)

    def test_mode_that_somebody_changes(self):
        powerd.MODE_CHECK, old = 0.3, powerd.MODE_CHECK
        self.addCleanup(setattr, powerd, 'MODE_CHECK', old)
        self.begin()
        self.board.send(p.PwrLimit(request=1, module_power=450))
        self.assertTrue(until(lambda: self.sys.set == 2))
        self.sys.set = 0                            # MAXN has no number of watts
        self.assertTrue(until(lambda: self.sys.set == 2, 5))
        self.board.send(p.PwrLimit(request=0, module_power=0xffff))
        self.assertTrue(until(lambda: self.sys.set == 1))
        self.sys.set = 2                            # less power stays
        time.sleep(2.5)
        self.assertEqual(self.sys.set, 2)

    def test_hot_drive(self):
        """The heat rules reach the power mode and the report. Their numbers are tested in test_heat.py."""
        self.d.heat.s['drive_wait'] = 0.5
        self.begin()
        self.assertTrue(until(lambda: self.sys.reports and self.sys.reports[-1] == (70, 'full')))
        self.sys.drive = 80.0
        self.assertTrue(until(lambda: self.sys.reports[-1][1] == 'half'))
        self.assertTrue(until(lambda: self.sys.reports[-1] == (40, 'half') and self.sys.set == 2))
        self.sys.drive = 83.0
        self.assertTrue(until(lambda: self.sys.reports[-1][1] == 'stop'))
        # The weakest mode is reached. That is no reason to forbid the car to move.
        self.assertFalse(self.board.messages(0x50)[-1].flags & 2)
        self.assertFalse(self.off())

    def test_service_hold(self):
        """The new system runs before the hold ends. The end is a normal stop."""
        self.begin()
        with self.assertLogs('rk1-powerd', 'WARNING') as logs:
            self.board.send(p.PwrState(state=6, reason=15, timer=5400))
            time.sleep(1.5)
            self.assertFalse(self.off())
            self.assertEqual(self.board.messages(0x50)[-1].state, READY)
            self.board.send(p.PwrState(state=4, reason=15, timer=60))
            self.assertTrue(until(self.off))
        self.assertIn('service hold of RK-PWR, 90 min left', logs.output[0])
        self.assertIn('SERVICE_HOLD', ' '.join(logs.output[1:]))
        self.assertEqual([m.action for m in self.board.messages(p.Shutdown.ID)], [1])

    def test_stop_without_client(self):
        self.deaf = 2
        self.begin()
        self.board.send(p.PwrState(state=4, reason=5, timer=60))
        self.assertTrue(until(self.off))
        s = self.board.messages(p.Shutdown.ID)
        self.assertEqual((len(s), s[0].action, s[0].timeout), (3, 1, 60))
        self.assertEqual(len(set(self.commands)), 1)
        self.assertEqual(self.board.messages(0x50)[-1].state, STOPPING)

    def test_stop_with_silent_client(self):
        self.begin()
        self.open_client()
        t = time.monotonic()
        self.board.send(p.PwrState(state=4, reason=5, timer=60))
        self.assertTrue(until(self.off))
        self.assertGreater(self.off()[0][1] - t, 0.9)
        self.client.send(HOST_STATE(state=READY))       # the client still knows nothing
        n = len(self.board.messages(0x50))
        self.assertTrue(until(lambda: len(self.board.messages(0x50)) > n))
        self.assertEqual(self.board.messages(0x50)[-1].state, STOPPING)

    def test_stop_with_client(self):
        self.begin()
        self.open_client()
        self.board.send(p.PwrState(state=4, reason=5, timer=60))
        time.sleep(0.2)
        self.client.send(p.Shutdown(action=1, timeout=60))
        self.assertTrue(until(self.off))
        self.assertEqual(len(self.board.messages(p.Shutdown.ID)), 1)    # the one of the client

    def test_client_cancels(self):
        """A stop of the client that it takes back. Only the answer of RK-PWR counts."""
        powerd.OS_STOP_WAIT, old = 1.0, powerd.OS_STOP_WAIT
        self.addCleanup(setattr, powerd, 'OS_STOP_WAIT', old)
        self.begin()
        self.open_client()
        self.client.send(p.Shutdown(action=1, timeout=60))
        self.assertTrue(until(lambda: self.d.client_stop_at))
        self.client.send(p.Shutdown(action=3, timeout=0))
        self.assertTrue(until(lambda: self.d.client_stop_at is None))
        time.sleep(1.5)
        self.assertFalse(self.off())
        self.client.send(p.Shutdown(action=2, timeout=60))              # power cycle ends the power too
        self.assertTrue(until(lambda: self.d.client_stop_at))
        self.refuse = True
        self.client.send(p.Shutdown(action=3, timeout=0))               # too late, RK-PWR does not take it back
        self.assertTrue(until(self.off))

    def test_board_runs_again_after_the_stop_of_the_client(self):
        powerd.OS_STOP_WAIT, old = 2.0, powerd.OS_STOP_WAIT
        self.addCleanup(setattr, powerd, 'OS_STOP_WAIT', old)
        self.begin()
        self.open_client()
        self.client.send(p.Shutdown(action=1, timeout=60))
        self.assertTrue(until(lambda: self.d.client_stop_at))
        self.board.send(p.PwrState(state=3, timer=0xffff))              # was on its way before the answer
        time.sleep(0.2)
        self.assertTrue(self.d.client_stop_at)
        time.sleep(1.0)
        self.board.send(p.PwrState(state=3, timer=0xffff))
        time.sleep(1.5)
        self.assertFalse(self.off())

    def test_slow_programs_do_not_stop_the_heartbeat(self):
        """RK-PWR drops the permission to move after 3.5 s without HOST_STATE."""
        self.begin()
        self.assertTrue(until(lambda: self.sys.calls))
        self.sys.slow = 4.0
        self.board.send(p.PwrLimit(request=1, module_power=400))
        self.assertTrue(until(lambda: self.sys.calls[-1] == ('mode', 2), 6))
        t = [t for t, f in self.board.got if f.type == 0x50]
        self.assertGreater(len(t), 4)
        self.assertLess(max(b - a for a, b in zip(t, t[1:])), 1.5)

    def test_recording_is_told(self):
        self.begin()
        self.open_client()
        self.client.send(HOST_STATE(state=RECORDING))
        self.assertTrue(until(lambda: self.sys.records is True))
        self.client.send(HOST_STATE(state=READY))
        self.assertTrue(until(lambda: self.sys.records is False))
        self.client.send(HOST_STATE(state=RECORDING))
        self.assertTrue(until(lambda: self.sys.records is True))
        self.assertTrue(until(lambda: self.sys.records is False, 5))    # the client went silent

    def test_ignition_comes_back(self):
        self.begin()
        self.open_client()
        self.board.send(p.PwrState(state=4, reason=5, timer=60))
        time.sleep(0.3)
        self.board.send(p.PwrState(state=3, timer=0xffff))
        time.sleep(1.2)
        self.assertFalse(self.off())

    def test_both_fans_stopped(self):
        self.begin()
        self.open_client()
        self.board.send(p.PwrLimit(request=2, module_power=0))
        self.board.send(p.PwrState(state=3, timer=0xffff))      # still running, that is no cancel
        self.assertTrue(until(self.off))

    def test_two_reasons_to_stop(self):
        """The ignition comes back, but the limit still wants the module to stop."""
        self.begin()
        self.open_client()
        self.board.send(p.PwrState(state=4, reason=5, timer=60))
        self.board.send(p.PwrLimit(request=2, module_power=0))
        time.sleep(0.2)
        self.board.send(p.PwrState(state=3, timer=0xffff))
        self.assertTrue(until(self.off))

    def test_system_goes_down(self):
        self.begin()
        self.sys.good = True
        self.d.running = False
        self.thread.join(3)
        self.assertEqual([m.action for m in self.board.messages(p.Shutdown.ID)], [1])
        self.assertFalse(self.off())

    def test_restart_of_the_service(self):
        self.begin()
        self.d.running = False
        self.thread.join(3)
        self.assertFalse(self.board.messages(p.Shutdown.ID))

    def test_noise(self):
        self.begin()
        os.write(self.board.fd, os.urandom(3000) + b'\0')
        self.board.send(p.PwrLimit(request=1, module_power=400))
        self.assertTrue(until(lambda: self.sys.calls[-1] == ('mode', 2)))


class Host(unittest.TestCase):
    """The class System on made-up files."""

    def test_files(self):
        with tempfile.TemporaryDirectory() as d:
            def put(path, text):
                os.makedirs(os.path.dirname(f'{d}/{path}'), exist_ok=True)
                with open(f'{d}/{path}', 'w', encoding='ascii') as f:
                    f.write(text)
            put('dt/compatible', 'rk1,rk-car-t5000\0rk1,rk-car\0nvidia,p3971\0')
            put('sys/class/thermal/thermal_zone0/type', 'cpu-thermal\n')
            put('sys/class/thermal/thermal_zone0/temp', '40000\n')
            put('sys/class/thermal/thermal_zone3/type', 'tj-thermal\n')
            put('sys/class/thermal/thermal_zone3/temp', '63500\n')
            put('sys/class/hwmon/hwmon2/label', 'RK-CAR 5V\n')
            put('sys/class/hwmon/hwmon2/power1_input', '1\n')
            put('sys/class/hwmon/hwmon5/label', 'RK-CAR SYS_VIN_HV\n')
            put('sys/class/hwmon/hwmon5/power1_input', '61250000\n')
            put('sys/class/hwmon/hwmon7/name', 'nvme\n')
            put('sys/class/hwmon/hwmon7/temp1_input', '58850\n')
            put('nvpmodel.conf', '< POWER_MODEL ID=0 NAME=MAXN >\nCPU 1\n< POWER_MODEL ID=1 NAME=120W >\n'
                '<POWER_MODEL ID=2 NAME=90W>\n< POWER_MODEL ID=3 NAME=70W >\n< PM_CONFIG DEFAULT=1 >\n')
            s = powerd.System(f'{d}/sys', f'{d}/dt', f'{d}/nvpmodel.conf')
            self.assertEqual(s.module(), p.ModuleType.T5000)
            self.assertEqual((s.temperature(), s.power(), s.drive_temperature()), (63.5, 61.25, 58.85))
            self.assertEqual(s.modes(), [(70, 3), (90, 2), (120, 1)])
            self.assertEqual(powerd.choose_mode(s.modes(), 100), (90, 2))
            self.assertEqual(powerd.choose_mode(s.modes(), 55), (70, 3))
            self.assertIsNone(powerd.choose_mode([], 55))
        empty = powerd.System('/none', '/none', '/none')
        self.assertEqual((empty.module(), empty.temperature(), empty.power(), empty.drive_temperature(), empty.modes()), (0, None, None, None, []))


if __name__ == '__main__':
    unittest.main()
