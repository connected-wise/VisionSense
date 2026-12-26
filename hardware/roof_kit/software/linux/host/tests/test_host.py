#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Host tools and settings of the kit, tested without a kit.

The switch, the machine and the clocks are models in this file. They show that
the logic fits the documents. They do not show that the documents are right.
RK1_DTB names a board tree with all pins filled, for example the one that
"make -C dt check" leaves in dt/out/test. KERNEL names the kernel source.
"""
import configparser
import contextlib
import ctypes
import glob
import importlib.machinery
import importlib.util
import io
import ipaddress
import json
import os
import re
import shutil
import socket
import stat
import subprocess
import sys
import tempfile
import threading
import time
import unittest

sys.dont_write_bytecode = True
HERE = os.path.dirname(os.path.abspath(__file__))
HOST = os.path.dirname(HERE)
LINUX = os.path.dirname(HOST)
ROOT = os.path.join(HOST, 'root')
LIB = os.path.join(ROOT, 'usr', 'lib', 'rk1')
NET = os.path.join(ROOT, 'etc', 'systemd', 'network')
sys.path[:0] = [LIB, os.path.join(LINUX, '..', '..', 'firmware', 'protocol', 'python')]
import rk1_i2c  # noqa: E402
import rk_proto as p  # noqa: E402


def load(name, path):
    loader = importlib.machinery.SourceFileLoader(name, path)
    m = importlib.util.module_from_spec(importlib.util.spec_from_loader(name, loader))
    loader.exec_module(m)
    return m


switch = load('rk1_switch', os.path.join(LIB, 'rk1-switch'))
rk1_time = load('rk1_time', os.path.join(LIB, 'rk1_time.py'))
clock = load('rk1_ts2phc', os.path.join(LIB, 'rk1-ts2phc'))
ros = load('rk1_ros', os.path.join(LIB, 'rk1-ros'))
gate = load('rk1_time_ready', os.path.join(LIB, 'rk1-time-ready'))
selftest = load('rk1_selftest', os.path.join(LIB, 'rk1-selftest'))


def ini(name):
    c = configparser.ConfigParser(strict=False, interpolation=None)
    c.optionxform = str
    c.read(os.path.join(NET, name))
    return c


class Ksz:
    """Registers of the switch: 16 bit address, big endian data, indirect access to the MMD registers."""

    def __init__(self, ident=0x00956710):
        self.reg, self.mmd, self.log, self.index = {}, {}, [], {}
        self.put(0, ident, 4)
        self.keeps = True
        for n in range(1, 6):
            self.mmd[(n, 7, 0x3c)] = 6      # Energy Efficient Ethernet is on after a start
            self.put(n << 12 | 0x102, 0x796d, 2)
            self.put(n << 12 | 0x030, 0x14, 1)

    def put(self, reg, value, size):
        for i, b in enumerate(value.to_bytes(size, 'big')):
            self.reg[reg + i] = b

    def value(self, reg, size=2):
        return int.from_bytes(bytes(self.reg.get(reg + i, 0) for i in range(size)), 'big')

    def transfer(self, addr, out, count=0):
        if addr != 0x5f:
            raise OSError(121, 'Remote I/O error')
        reg, data = int.from_bytes(out[:2], 'big'), out[2:]
        port, low = reg >> 12, reg & 0xfff
        setup = self.value(port << 12 | 0x11a)
        key = (port, setup & 31, self.index.get(port, 0))
        if count:
            if low == 0x11c and setup >> 14 == 1:
                return self.mmd.get(key, 0).to_bytes(2, 'big')
            return bytes(self.reg.get(reg + i, 0) for i in range(count))
        if not self.keeps and low == 0x514:
            return b''
        value = int.from_bytes(data, 'big')
        if low == 0x11c:
            if setup >> 14 == 1:
                self.mmd[key] = value
                self.log.append((port, 'mmd', setup & 31, key[2], value))
            else:
                self.index[port] = value
        else:
            self.put(reg, value, len(data))
            self.log.append((port, low, value))
        return b''


class Switch(unittest.TestCase):
    def test_setup(self):
        chip = Ksz()
        sw = switch.Switch(chip)
        self.assertEqual(sw.check_id(), 0x10)
        self.assertEqual(len(sw.faults({1, 2})), 3)
        chip.put(0x514, 0x00bc, 2)      # 802.1AS and peer to peer on
        chip.log.clear()
        sw.set_up({1, 2})
        self.assertEqual(sw.faults({1, 2}), [])
        self.assertEqual(chip.value(0x514), 0x0079)
        self.assertTrue(chip.value(0x500) & 2)
        for n in (1, 2):
            mine = [e[1:] for e in chip.log if e[0] == n]
            self.assertEqual([e for e in mine if e[0] == 0x100], [(0x100, 0x2100), (0x100, 0x1200)])
            first, second = mine.index((0x100, 0x2100)), mine.index((0x100, 0x1200))
            writes = [i for i, e in enumerate(mine) if e[0] == 'mmd']
            self.assertEqual(len(writes), 22)
            self.assertTrue(first < min(writes) and max(writes) < second)
            self.assertEqual(chip.value(n << 12 | 0xb04, 1), 6)
        for n in (3, 4, 5):
            self.assertEqual(chip.value(n << 12 | 0x100), 0x0800)
        for n in (3, 4, 5, 6, 7):
            self.assertEqual(chip.value(n << 12 | 0xb04, 1), 1)

    def test_errata_are_those_of_the_kernel(self):
        src = os.environ.get('KERNEL')          # "make check" passes it on
        if not src:
            self.skipTest('KERNEL does not name the folder of the kernel source')
        with open(f'{src}/drivers/net/phy/micrel.c', encoding='utf-8') as f:
            body = f.read().split('ksz9477_errata_writes[] = {')[1].split('};')[0]
        kernel = [tuple(int(x, 16) for x in m) for m in re.findall(r'\{(0x\w+), (0x\w+), (0x\w+)\}', body)]
        self.assertEqual(kernel, list(switch.ERRATA))

    def test_wrong_chip(self):
        with self.assertRaises(RuntimeError):
            switch.Switch(Ksz(0x00989700)).check_id()

    def test_links(self):
        chip = Ksz()
        chip.put(0x2102, 0x7949, 2)
        self.assertEqual(switch.Switch(chip).links({1, 2}), {1: 1000, 2: 0})

    def test_watch(self):
        chip, out = Ksz(), io.StringIO()
        old, sys.stdout = sys.stdout, out
        try:
            switch.watch(switch.Switch(chip), {1, 2}, 0, 3)
            self.assertEqual(len([e for e in chip.log if e == (1, 0x100, 0x1200)]), 1)
            chip.put(0x514, 0, 2)                                   # brown-out
            switch.watch(switch.Switch(chip), {1, 2}, 0, 3)
            self.assertEqual(len([e for e in chip.log if e == (1, 0x100, 0x1200)]), 2)
            chip.put(0x514, 0, 2)
            chip.keeps = False
            err, sys.stderr = sys.stderr, io.StringIO()
            try:
                switch.watch(switch.Switch(chip), {1, 2}, 0, 9)
                self.assertEqual(sys.stderr.getvalue().count('giving up'), 1)
            finally:
                sys.stderr = err
            self.assertEqual(len([e for e in chip.log if e == (1, 0x100, 0x1200)]), 5)
        finally:
            sys.stdout = old


class I2c(unittest.TestCase):
    def test_structures(self):
        """Compared with the C compiler, because a wrong layout would write to wrong addresses."""
        code = '''#include <stdio.h>
#include <stddef.h>
#include <linux/i2c.h>
#include <linux/i2c-dev.h>
int main(void){printf("%zu %zu %zu %zu %zu %d %d\\n", sizeof(struct i2c_msg), offsetof(struct i2c_msg, len), offsetof(struct i2c_msg, buf),
sizeof(struct i2c_rdwr_ioctl_data), offsetof(struct i2c_rdwr_ioctl_data, nmsgs), I2C_RDWR, I2C_M_RD);}'''
        if not shutil.which('gcc'):
            self.skipTest('no compiler')
        with tempfile.TemporaryDirectory() as d:
            subprocess.run(['gcc', '-xc', '-', '-o', f'{d}/a'], input=code.encode(), check=True)
            got = [int(x) for x in subprocess.run([f'{d}/a'], stdout=subprocess.PIPE, check=True).stdout.split()]
        m, r = rk1_i2c.Msg, rk1_i2c.Rdwr
        self.assertEqual(got, [ctypes.sizeof(m), m.len.offset, m.buf.offset, ctypes.sizeof(r), r.nmsgs.offset, rk1_i2c.I2C_RDWR, rk1_i2c.I2C_M_RD])


class TimeGate(unittest.TestCase):
    GOOD = 'ts2phc[812.4]: sens0 offset         {} s2 freq   +1234\n'

    def test_counting(self):
        g = gate.Gate()
        for i in range(9):
            self.assertFalse(g.line(self.GOOD.format(-12), i))
        self.assertTrue(g.line(self.GOOD.format(999), 9))
        for bad in (self.GOOD.format(1000), self.GOOD.format(-4000), self.GOOD.replace('s2', 's1').format(3)):
            g = gate.Gate()
            for i in range(9):
                g.line(self.GOOD.format(5), i)
            self.assertFalse(g.line(bad, 9))
            self.assertFalse(g.line(self.GOOD.format(5), 10))
        g = gate.Gate()
        for i in range(9):
            g.line(self.GOOD.format(5), i)
        self.assertFalse(g.line(self.GOOD.format(5), 20))       # a gap starts the count again
        self.assertFalse(g.line('ts2phc: nmea: unable to connect', 21))

    def run_gate(self, script, wait, phc=0):
        with tempfile.TemporaryDirectory() as d:
            for name, code in (('systemctl', 0), ('phc_ctl', phc)):
                with open(f'{d}/{name}', 'w', encoding='ascii') as f:
                    f.write(f'#!/bin/sh\necho {name} "$@" >>{d}/calls\nexit {code}\n')
                os.chmod(f'{d}/{name}', 0o755)
            r = subprocess.run([sys.executable, '-B', os.path.join(LIB, 'rk1-time-ready'), '--wait', str(wait), '--state', f'{d}/run/time', '--follow', 'sh', '-c', script],
                               env={**os.environ, 'PATH': f'{d}:{os.environ["PATH"]}'}, stdout=subprocess.PIPE, stderr=subprocess.STDOUT, check=False)

            def text(name):
                try:
                    with open(f'{d}/{name}', encoding='ascii') as f:
                        return f.read()
                except FileNotFoundError:
                    return None
            return r.returncode, text('run/time'), text('calls')

    def test_locked(self):
        line = self.GOOD.format(7).strip()
        self.assertEqual(self.run_gate(f'for i in 1 2 3 4 5 6 7 8 9 10; do echo "{line}"; sleep 0.02; done; exec sleep 60', 20), (0, 'locked\n', None))

    def test_no_pps(self):
        calls = 'systemctl stop rk1-ts2phc.service\nphc_ctl -q sens0 set adj 37\n'
        self.assertEqual(self.run_gate('echo waiting; exec sleep 60', 1), (0, 'free\n', calls))
        self.assertEqual(self.run_gate('exec sleep 60', 0.5, phc=1), (1, None, calls))
        self.assertEqual(self.run_gate('true', 9), (1, None, None))


    def late(self, sentences, gate_result, records=(), state='free'):
        """Runs the late mode. gate_result: what the gate leaves after each restart."""
        with tempfile.TemporaryDirectory() as d:
            def put(name, text):
                gate.write_state(f'{d}/{name}', text)
            log, results, seen = [], list(gate_result), []
            if state:
                put('time', state)
            left = list(records)

            def run(words, **_):
                log.append(' '.join(words[:3]))
                seen.append(os.path.exists(f'{d}/syncing'))
                if words[0] == 'systemctl':
                    put('time', results.pop(0))

            def sleep(seconds):
                log.append(seconds)
                if left:
                    put('recording', left.pop(0))
            old = gate.subprocess.run, gate.time.sleep
            gate.subprocess.run, gate.time.sleep = run, sleep
            out, sys.stdout = sys.stdout, io.StringIO()
            try:
                self.assertEqual(gate.Late(d, lambda: iter(sentences)).run(), 0)
                text = sys.stdout.getvalue()
            finally:
                gate.subprocess.run, gate.time.sleep = old
                sys.stdout = out
            self.assertFalse(os.path.exists(f'{d}/syncing'))
            self.assertTrue(all(seen))          # the recorder was told all the time
            return log, text

    def test_late_fix(self):
        good, hold, bad = ['PRK1T', '37', 'A', '0', 'A'], ['PRK1T', '37', 'A', '0', 'H'], ['PRK1T', '37', 'V', '0', 'A']
        rmc = ['GNRMC', '101112.00', 'A']
        steps = ['systemctl restart rk1-ts2phc.service', 'chronyc waitsync 60']
        log, _ = self.late([bad, [], rmc] + [good, rmc] * 10, ['locked'])
        self.assertEqual(log, [3.0, *steps])
        log, _ = self.late([good] * 9 + [hold] + [good] * 9 + [[]] + [good] * 10, ['locked'])      # counts again after each gap
        self.assertEqual(log, [3.0, *steps])
        # A recording runs, then one starts in the last moment, then nothing records.
        log, text = self.late([good] * 10, ['locked'], ['yes', 'yes', 'no', 'no', 'no'])
        self.assertEqual(log, [3.0, 3.0, 3.0, 3.0, *steps])
        self.assertEqual(text.count('a recording runs'), 1)
        # Fix, but no PPS at the I210. The pause gets longer.
        log, text = self.late([good] * 10, ['free', 'free', 'locked'])
        self.assertEqual([x for x in log if x != 3.0], [steps[0], 60.0, steps[0], 120.0, *steps])
        self.assertIn('no good PPS', text)
        self.assertEqual(self.late([], [], state='locked')[0], [])

    def test_late_option(self):
        """The program with its option, against a server like the one of rk_nav."""
        def line(body):
            return f'${body}*{rk1_time.checksum(body):02X}\r\n'.encode()
        with tempfile.TemporaryDirectory() as d:
            os.makedirs(f'{d}/run')
            gate.write_state(f'{d}/run/time', 'free')
            for name, code in (('systemctl', f'echo locked >{d}/run/time'), ('chronyc', 'true')):
                with open(f'{d}/{name}', 'w', encoding='ascii') as f:
                    f.write(f'#!/bin/sh\necho {name} "$@" >>{d}/calls\n{code}\n')
                os.chmod(f'{d}/{name}', 0o755)
            server = socket.create_server(('127.0.0.1', 0))
            self.addCleanup(server.close)

            def serve():
                c, _ = server.accept()
                with c, contextlib.suppress(OSError):
                    while True:
                        c.sendall(line('GNRMC,101112.00,A,,,,,,,251226,,,A') + line('PRK1T,37,A,0,A'))
                        time.sleep(0.02)
            threading.Thread(target=serve, daemon=True).start()
            code = f"""import runpy, sys
sys.path.insert(0, {LIB!r})
import rk1_time
rk1_time.sentences.__defaults__ = (('127.0.0.1', {server.getsockname()[1]}), 0.1, 5.0)
sys.argv = ['rk1-time-ready', '--late', '--state', {d + '/run/time'!r}]
runpy.run_path({os.path.join(LIB, 'rk1-time-ready')!r}, run_name='__main__')"""
            r = subprocess.run([sys.executable, '-B', '-c', code], env={**os.environ, 'PATH': f'{d}:{os.environ["PATH"]}'},
                               stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=30, check=False)
            self.assertEqual(r.returncode, 0, r.stdout)
            with open(f'{d}/calls', encoding='ascii') as f:
                self.assertEqual(f.read(), 'systemctl restart rk1-ts2phc.service rk1-time-ready.service\nchronyc waitsync 60 0.001 0 1\n')


class LeapSeconds(unittest.TestCase):
    DAY = 86400

    def test_sentences(self):
        self.assertEqual(rk1_time.fields('$PRK1T,37,A,0,A*%02X\r\n' % rk1_time.checksum('PRK1T,37,A,0,A')), ['PRK1T', '37', 'A', '0', 'A'])
        self.assertEqual(rk1_time.fields('$PRK1T,38,A,0,A*%02X' % rk1_time.checksum('PRK1T,37,A,0,A')), [])
        self.assertEqual(rk1_time.fields('garbage'), [])
        self.assertEqual(rk1_time.utc_of('GNRMC,080000.00,A,,,,,,,251226,,,A'.split(',')), 1798185600)
        self.assertIsNone(rk1_time.utc_of('GNRMC,080000.00,V,,,,,,,251226,,,N'.split(',')))

    def test_system_list(self):
        if not os.path.exists(rk1_time.SYSTEM_LIST):
            self.skipTest('no tzdata')
        entries, end = rk1_time.read_list()
        self.assertEqual((entries[0], entries[-1], len(entries)), ((2272060800, 10), (3692217600, 37), 28))
        # A list that is still good goes on as it is.
        now = end - 40 * self.DAY
        self.assertEqual(rk1_time.make_list(entries, end, now, 37), (entries, end, False))
        with tempfile.TemporaryDirectory() as d:
            with open(f'{d}/list', 'w', encoding='ascii') as f:
                f.write(rk1_time.list_text(entries, end))
            self.assertEqual(rk1_time.read_list(f'{d}/list'), (entries, end))

    def test_old_list(self):
        entries, end = [(3644697600, 36), (3692217600, 37)], 1000 * self.DAY * 17
        now = end + 500 * self.DAY
        out, new_end, changed = rk1_time.make_list(entries, end, now, 37)
        self.assertEqual((out, new_end, changed), (entries, now + 90 * self.DAY, True))
        out, _, _ = rk1_time.make_list(entries, end, now, 38)           # one came while nobody updated the list
        self.assertEqual(out[:2], entries)
        self.assertEqual(out[2][1], 38)
        self.assertTrue(entries[1][0] < out[2][0] <= now + rk1_time.NTP)
        self.assertEqual(rk1_time.time.gmtime(out[2][0] - rk1_time.NTP)[2:6], (1, 0, 0, 0))
        # One is announced for the next midnight.
        out, _, _ = rk1_time.make_list(entries, end, now, 37, 1)
        self.assertEqual(out[-1], ((now // self.DAY + 1) * self.DAY + rk1_time.NTP, 38))
        self.assertEqual(rk1_time.make_list(out, now + 99 * self.DAY, now, 37, 1)[2], False)
        self.assertEqual(rk1_time.make_list([], None, now, 37)[0], [(3692217600, 37)])
        self.assertEqual(len(rk1_time.make_list([(i, i) for i in range(28)], None, now, 40)[0]), 28)

    def test_wait_for_the_node(self):
        rmc, off = 'GNRMC,080000.00,A,,,,,,,251226,,,A'.split(','), 'GNRMC,080000.00,V,,,,,,,251226,,,N'.split(',')
        good = ['PRK1T', '37', 'A', '0', 'A']
        out, sys.stdout = sys.stdout, io.StringIO()
        try:
            self.assertEqual(clock.today(iter([[], [], off, ['PRK1T', '37', 'V', '0', 'A'], good, rmc, good])), (1798185600, 37, 0))
            self.assertEqual(sys.stdout.getvalue().count('waiting'), 1)
        finally:
            sys.stdout = out
        self.assertEqual(clock.today(iter([rmc] * 9)), (1798185600, None, 0))       # another program sends the time


class Ros(unittest.TestCase):
    def test_plan(self):
        with tempfile.TemporaryDirectory() as d:
            def plan(text):
                with open(f'{d}/conf', 'w', encoding='ascii') as f:
                    f.write(text)
                return ros.plan(f'{d}/conf')
            self.assertIsNone(plan('[power]\n'))
            self.assertIsNone(ros.plan(os.path.join(ROOT, 'etc/rk1/host.conf')))
            for wrong in ('[ros]\nworkspace = /none/setup.bash\nuser = kit\n', f'[ros]\nworkspace = {d}/conf\n'):
                with self.assertRaises(ValueError):
                    plan(wrong)
            os.makedirs(f'{d}/my ws')
            with open(f'{d}/my ws/setup.bash', 'w', encoding='ascii') as f:
                f.write('ros2() { echo "$# $*"; }\nenabled=$#\nexport enabled\n')
            user, command = plan(f'[ros]\nworkspace = {d}/my ws/setup.bash\nuser = kit\nlaunch = rk1_bringup kit.launch.py record:=raw\n')
            self.assertEqual(user, 'kit')
            command[2] = command[2].replace('exec ros2', 'ros2')
            r = subprocess.run(command, stdout=subprocess.PIPE, text=True, check=True)
            self.assertEqual(r.stdout, '4 launch rk1_bringup kit.launch.py record:=raw\n')


class Names(unittest.TestCase):
    """udev and networkd files against the device tree sources of the kit."""

    def test_radars(self):
        spec = {'radar0': 2, 'radar1': 5, 'radar2': 5, 'radar3': 5, 'radar4': 5}
        paths = set()
        for name, rate in spec.items():
            link, net = ini(f'10-{name}.link'), ini(f'20-{name}.network')
            self.assertEqual((link['Link']['Name'], net['Match']['Name']), (name, name))
            self.assertEqual((net['CAN']['BitRate'], net['CAN']['DataBitRate'], net['CAN']['FDMode']), ('500K', f'{rate}M', 'yes'))
            self.assertEqual(net['Link']['ActivationPolicy'], 'manual')
            paths.add(link['Match']['Path'])
        self.assertEqual(len(paths), 5)

    def test_addresses(self):
        """The fixed address of the cabin port lies outside of the cabin network and of the sensor network, and chrony answers there."""
        own = ipaddress.ip_interface(ini('20-uplink0.network')['Address']['Address'])
        sensors = ipaddress.ip_interface(ini('20-sens0.network')['Network']['Address'])
        with open(os.path.join(ROOT, 'etc', 'chrony', 'rk1.conf'), encoding='ascii') as f:
            allowed = [ipaddress.ip_network(line.split()[1]) for line in f if line.startswith('allow')]
        self.assertIn(own.network, allowed)
        others = [n for n in allowed if n != own.network] + [sensors.network]
        self.assertEqual(len(others), 2)
        self.assertFalse([n for n in others if n.overlaps(own.network)])
        with open(os.path.join(HOST, 'install.sh'), encoding='utf-8') as f:
            self.assertIn(str(own), f.read())

    def test_paths_are_in_the_tree(self):
        dtb = os.environ.get('RK1_DTB', os.path.join(LINUX, 'dt', 'out', 'test', 'rk-car-t4000.dtb'))
        if not os.path.exists(dtb) or not shutil.which('fdtget'):
            self.skipTest('no RK1_DTB')

        def get(node, prop, *opt):
            return subprocess.run(['fdtget', *opt, dtb, node, prop], stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, check=False).stdout.split()
        for n in range(5):
            m = re.fullmatch(r'platform-(\w+)\.spi-cs-(\d)', ini(f'10-radar{n}.link')['Match']['Path'])
            node = f'/bus@0/spi@{m[1]}/can@{m[2]}'
            self.assertEqual(get(node, 'compatible'), ['microchip,mcp251863', 'microchip,mcp2518fd'], node)
            self.assertEqual(get(node, 'reg'), [m[2]])
            self.assertEqual(get('/__symbols__', f'rk_radar{n}'), [node])
        m = re.fullmatch(r'platform-(\w+)\.ethernet', ini('10-uplink0.link')['Match']['Path'])
        self.assertEqual(get(f'/bus@0/ethernet@{m[1]}', 'nvidia,if-name'), ['uplink0'])
        self.assertEqual(get(f'/bus@0/ethernet@{m[1]}', 'status'), ['okay'])
        for alias in ('rk-pwr-uart', 'rk-nav-uart', 'rk-sys-i2c', 'rk-net-i2c', 'rk-cam-i2c'):
            path = get('/aliases', alias)
            self.assertEqual(len(path), 1, alias)
            self.assertEqual(get(path[0], 'status'), ['okay'], alias)

    def test_cameras(self):
        with open(os.path.join(ROOT, 'usr/lib/udev/rules.d/70-rk1.rules'), encoding='ascii') as f:
            rules = dict(re.findall(r'\*-00(\d\d)", SYMLINK\+="rk_cam(\d)"', f.read()))
        with open(os.path.join(LINUX, 'dt', 'rk-cam4.dtsi'), encoding='ascii') as f:
            tree = dict((al, n) for n, al in re.findall(r'RK_CAMERA\([ab], (\d), (\d\d),', f.read()))
        self.assertEqual(rules, tree)
        self.assertEqual(len(tree), 6)

    def test_dt_link(self):
        with tempfile.TemporaryDirectory() as d:
            base = f'{d}/sys/firmware/devicetree/base'
            nodes = {'uart': '/bus@0/serial@5', 'nav': '/bus@0/serial@6', 'i2c': '/bus@0/i2c@7', 'other': '/bus@0/serial@8'}
            for n in nodes.values():
                os.makedirs(base + n)
            os.makedirs(f'{base}/aliases')
            for alias, n in (('rk-pwr-uart', 'uart'), ('rk-nav-uart', 'nav'), ('rk-net-i2c', 'i2c'), ('serial0', 'other')):
                with open(f'{base}/aliases/{alias}', 'wb') as f:
                    f.write(nodes[n].encode() + b'\0')

            def device(path, node, depth):
                """depth: port devices between the class device and the controller, as newer kernels have them"""
                ctl = f'{d}/sys/devices/platform/{node[7:]}'
                os.makedirs(ctl, exist_ok=True)
                if not os.path.lexists(f'{ctl}/of_node'):
                    os.symlink(base + node, f'{ctl}/of_node')
                parent = ctl + '/port' * depth
                os.makedirs(f'{parent}/{path}')
                os.symlink(parent, f'{parent}/{path}/device')
                return f'{parent}/{path}'[len(f'{d}/sys'):]

            def name(path):
                r = subprocess.run([os.path.join(ROOT, 'usr/lib/udev/rk1-dt-link'), path], env={**os.environ, 'RK1_SYSFS': f'{d}/sys', 'RK1_DT': base},
                                   stdout=subprocess.PIPE, stderr=subprocess.DEVNULL, text=True, check=False)
                return r.returncode, r.stdout.strip()
            self.assertEqual(name(device('tty/ttyAMA3', nodes['uart'], 2)), (0, 'rk_pwr_uart'))
            self.assertEqual(name(device('tty/ttyAMA1', nodes['nav'], 0)), (0, 'rk_nav'))
            self.assertEqual(name(device('i2c-dev/i2c-4', nodes['i2c'], 1)), (0, 'rk_i2c_net'))
            self.assertEqual(name(device('tty/ttyAMA0', nodes['other'], 0))[0], 1)
            self.assertEqual(name('/no/such')[0], 1)


class FakeKit(selftest.Kit):
    """A kit without a fault, made of files, frames and command answers."""

    def __init__(self, root):
        super().__init__(root)
        self.busy, self.frames, self.after_sleep = set(), {}, []
        self.answers = {}
        put = self.put
        put('/proc/device-tree/compatible', 'rk1,rk-car-t4000\0rk1,rk-car\0')
        put('/proc/device-tree/model', 'RK-CAR\0')
        for i, (label, mv) in enumerate((('RK-CAR 5V', 5010), ('RK-CAR 3V3', 3290), ('RK-CAR SYS_VIN_HV', 15880), ('RK-CAR 5V_AON', 4990))):
            put(f'/sys/class/hwmon/hwmon{i}/label', label)
            put(f'/sys/class/hwmon/hwmon{i}/in1_input', mv)
        for d in ('rk_pwr', 'rk_nav', 'tpmrm0', 'ptp_sens0', 'pps_nav'):
            put(f'/dev/{d}', '')
        self.frames['/dev/rk_pwr'] = [p.PwrState(state=3, timer=0xffff), p.PwrThermal(fan_speed=[2400, 2450]), p.PwrRails(battery=1380)]
        self.frames['/dev/rk_nav'] = [p.Heartbeat(), p.TimeStatus(state=2), p.NavHealth(cn0_main=44, cn0_heading=43)] + [p.Imu()] * 600
        put('/sys/class/nvme/nvme0/model', 'DISK')
        for k, v in (('current_link_width', 4), ('current_link_speed', '16.0 GT/s PCIe'), ('max_link_speed', '16.0 GT/s PCIe')):
            put(f'/sys/class/nvme/nvme0/device/{k}', v)
        for port, speed in (('sens0', 1000), ('uplink0', 10000)):
            put(f'/sys/class/net/{port}/carrier', 1)
            put(f'/sys/class/net/{port}/speed', speed)
        for n in range(5):
            put(f'/sys/class/net/radar{n}/statistics/rx_packets', 100)
            self.after_sleep.append((f'/sys/class/net/radar{n}/statistics/rx_packets', 1100))
            self.answers[('ip', '-details', '-statistics', '-json', 'link', 'show', f'radar{n}')] = (0, json.dumps([{
                'flags': ['NOARP', 'UP'], 'linkinfo': {'info_kind': 'can', 'info_data': {'state': 'ERROR-ACTIVE'}}, 'stats64': {'rx': {'packets': 100}}}]))
        put('/sys/class/pps/pps0/assert', '1790000000.000000123#77')
        self.after_sleep.append(('/sys/class/pps/pps0/assert', '1790000003.000000125#80'))
        put('/run/rk1/time', 'locked')
        self.answers[('chronyc', '-c', 'tracking')] = (0, '474E5353,GNSS,1,1790000000.1,0.000000123,-0.0000001,0.0000002,-3.1,0.0,0.01,0.000001,0.00001,1.0,Normal\n')
        for bus, board, links in ((30, 'RK-CAM4-A', 4), (32, 'RK-CAM4-B', 2)):
            d = f'/sys/bus/i2c/drivers/rk_gmsl/{bus}-0027'
            put(f'{d}/ready', 1)
            put(f'{d}/of_node/label', board)
            for n in range(links):
                put(f'{d}/of_node/link@{n}/reg', '')
                put(f'{d}/link{n}/state', 'up')
                put(f'{d}/link{n}/current_ma', 201)
        put('/sys/bus/usb/devices/usb1/x', '')
        put('/sys/bus/usb/devices/1-1/x', '')
        put('/sys/class/thermal/thermal_zone4/type', 'tj-thermal')
        put('/sys/class/thermal/thermal_zone4/temp', 61000)
        put('/sys/class/hwmon/hwmon9/name', 'pwm_tach')
        put('/sys/class/hwmon/hwmon9/rpm', 3100)
        self.heat()
        put('/usr/share/zoneinfo/leap-seconds.list', '#@ 4023129600\n3692217600 37\n')     # 2027-06-28
        self.clock, self.nav_runs = 1782864000, True                                        # 2026-07-01
        self.answers[('nvpmodel', '-q')] = (0, 'NV Power Mode: 70W\n1\n')
        os.makedirs(root + '/etc/rk1')
        shutil.copy(os.path.join(ROOT, 'etc/rk1/host.conf'), root + '/etc/rk1/')

    def heat(self, drive=62.0, power=58.0, watt=70, **settings):
        rule = selftest.rk1_heat.Power(selftest.rk1_heat.settings(section=settings), watt > 90)
        selftest.rk1_heat.Report.write(rule, rule.step(0, drive, power, watt), power, self.root + '/run/rk1/heat')

    def put(self, name, text):
        os.makedirs(os.path.dirname(self.root + name), exist_ok=True)
        with open(self.root + name, 'w', encoding='ascii') as f:
            f.write(f'{text}\n' if text != '' else '')

    def run(self, *words, timeout=10):
        if words[0] == 'v4l2-ctl':
            cam = re.search(r'rk_cam(\d)', words[2])[1]
            return self.answers.get(('cam', cam), (0, '<<<<<<<<<<<<<<<< 30.02 fps\n<<<<<<<< 29.98 fps\n'))
        return self.answers.get(words, (0, ''))

    def sleep(self, seconds):
        for name, text in self.after_sleep:
            if ('pps' in name) == (seconds > 3):
                self.put(name, text)

    def in_use(self, name):
        return name in self.busy

    def port_open(self, number):
        return self.nav_runs

    def now(self):
        return self.clock

    def listen(self, name, seconds):
        return [p.Frame(m.ID, i, 0, m.pack()) for i, m in enumerate(self.frames[name])], None


class SelfTest(unittest.TestCase):
    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.kit = FakeKit(self.dir.name)
        self.addCleanup(self.dir.cleanup)

    def run_it(self):
        out = io.StringIO()
        return selftest.test(self.kit, out=out), out.getvalue()

    def test_good_kit(self):
        results, text = self.run_it()
        self.assertEqual({k: v for k, v in results.items() if v[0] != 'PASS'}, {})
        self.assertIn('19 passed, 0 failed, 0 not tested', text)
        self.assertNotIn('leap', text)

    def one(self, name, result, word):
        results, _ = self.run_it()
        self.assertEqual(results[name][0], result, results[name])
        self.assertIn(word, results[name][1])
        self.assertEqual([k for k, v in results.items() if v[0] != 'PASS'], [name], results)

    def drop(self, name):
        path = self.dir.name + name
        shutil.rmtree(path) if os.path.isdir(path) else os.unlink(path)

    def test_faults(self):
        def frames(dev, i, m):
            return lambda k: k.frames[dev].__setitem__(i, m)

        def answer(words, code, text):
            return lambda k: k.answers.__setitem__(words, (code, text))
        radar = ('ip', '-details', '-statistics', '-json', 'link', 'show', 'radar3')
        cases = [
            ('tree', 'FAIL', 'not the tree', lambda k: k.put('/proc/device-tree/compatible', 'nvidia,p3971')),
            ('supplies', 'FAIL', '3V3 is 3.00 V', lambda k: k.put('/sys/class/hwmon/hwmon1/in1_input', 3000)),
            ('supplies', 'FAIL', '5V_AON: no INA219', lambda k: self.drop('/sys/class/hwmon/hwmon3')),
            ('power_board', 'FAIL', 'silent', lambda k: k.frames.__setitem__('/dev/rk_pwr', [])),
            ('power_board', 'FAIL', 'BUS_LOW', frames('/dev/rk_pwr', 0, p.PwrState(state=3, faults=16))),
            ('power_board', 'FAIL', 'stands still', frames('/dev/rk_pwr', 1, p.PwrThermal(flags=16))),
            ('power_board', 'FAIL', 'service hold, 100 min left', frames('/dev/rk_pwr', 0, p.PwrState(state=6, timer=6010))),
            ('power_board', 'SKIP', 'ROS', lambda k: k.busy.add('/dev/rk_pwr')),
            ('nav_board', 'FAIL', 'IMU messages', lambda k: k.frames['/dev/rk_nav'].__delitem__(slice(100, None))),
            ('nav_board', 'FAIL', 'faults: PPS_MISSING', frames('/dev/rk_nav', 0, p.Heartbeat(faults=32))),
            ('nav_board', 'FAIL', 'faults: PPS_MISSING', frames('/dev/rk_nav', 0, p.Heartbeat(faults=32 | 1 << 17))),
            ('disk', 'FAIL', 'x2', lambda k: k.put('/sys/class/nvme/nvme0/device/current_link_width', 2)),
            ('disk', 'FAIL', 'no disk', lambda k: self.drop('/sys/class/nvme/nvme0')),
            ('tpm', 'FAIL', '0x2E', lambda k: self.drop('/dev/tpmrm0')),
            ('sensor_port', 'FAIL', '1531', lambda k: self.drop('/sys/class/net/sens0')),
            ('sensor_port', 'FAIL', '100 Mbit/s', lambda k: k.put('/sys/class/net/sens0/speed', 100)),
            ('switch', 'FAIL', 'transparent', answer(('/usr/lib/rk1/rk1-switch', 'status'), 1, 'transparent clock is off\n')),
            ('lidar', 'FAIL', 'does not answer', answer(('ping', '-c3', '-i0.3', '-W1', '192.168.60.10'), 1, '')),
            ('radars', 'FAIL', 'radar3 missing', answer(radar, 1, '')),
            ('radars', 'FAIL', 'radar3 BUS-OFF', answer(radar, 0, json.dumps([{'flags': ['UP'], 'linkinfo': {'info_data': {'state': 'BUS-OFF'}}}]))),
            ('radars', 'FAIL', 'radar0 is silent', lambda k: k.after_sleep.pop(0)),
            ('pps', 'FAIL', 'no pulse', lambda k: k.after_sleep.pop()),
            ('clocks', 'FAIL', 'without PPS', lambda k: k.put('/run/rk1/time', 'free')),
            ('clocks', 'FAIL', 'not finished', lambda k: self.drop('/run/rk1/time')),
            ('clocks', 'FAIL', 'rk_nav does not run', lambda k: (self.drop('/run/rk1/time'), setattr(k, 'nav_runs', False))),
            ('clocks', 'FAIL', 'us off', answer(('chronyc', '-c', 'tracking'), 0, 'X,GNSS,1,1.0,-0.0021,0,0')),
            ('cameras', 'FAIL', 'camera 4 (RK-CAM4-B link 0): locking, has current', lambda k: k.put('/sys/bus/i2c/drivers/rk_gmsl/32-0027/link0/state', 'locking')),
            ('cameras', 'FAIL', 'camera 2: link is up, but no frames', answer(('cam', '2'), 124, '')),
            ('cameras', 'FAIL', 'camera 1: 15.00', answer(('cam', '1'), 0, '15.00 fps')),
            ('cameras', 'SKIP', 'cameras 1, 3 are in use', lambda k: k.busy.update(('/dev/rk_cam1', '/dev/rk_cam3'))),
            ('fan', 'FAIL', 'stands still', lambda k: k.put('/sys/class/hwmon/hwmon9/rpm', 0)),
            ('fan', 'FAIL', 'no tachometer', lambda k: self.drop('/sys/class/hwmon/hwmon9')),
            ('uplink', 'SKIP', 'no cable', lambda k: k.put('/sys/class/net/uplink0/carrier', 0)),
            ('module', 'FAIL', 'above', answer(('nvpmodel', '-q'), 0, 'NV Power Mode: MAXN\n0\n')),
            ('module', 'FAIL', '95 degC', lambda k: k.put('/sys/class/thermal/thermal_zone4/temp', 95000)),
            ('heat', 'FAIL', 'rk1-powerd', lambda k: self.drop('/run/rk1/heat')),
            ('heat', 'FAIL', 'nvme', lambda k: k.heat(drive=None)),
            ('heat', 'FAIL', 'INA219', lambda k: k.heat(power=None)),
            ('heat', 'FAIL', 'recording stopped', lambda k: k.heat(drive=83.0)),
            ('heat', 'FAIL', 'limited because of U11', lambda k: k.heat(drive=100.0, power=99.0, watt=100)),
            ('heat', 'FAIL', 'without pad P14', lambda k: k.heat(watt=100, pad_p14='no')),
            ('heat', 'FAIL', 'drive_stop = 82 degC', lambda k: k.heat(drive_stop='82 degC')),
            ('services', 'FAIL', 'rk1-switch', answer(('systemctl', 'is-active', '--quiet', 'rk1-switch'), 3, '')),
        ]
        for name, result, word, harm in cases:
            with self.subTest(name=name, word=word):
                with tempfile.TemporaryDirectory() as d:
                    old, self.dir = self.dir, type('D', (), {'name': d})
                    self.kit = FakeKit(d)
                    harm(self.kit)
                    try:
                        self.one(name, result, word)
                    finally:
                        self.dir = old

    def test_nav_board_misses_the_host(self):
        """Only the ROS node talks to RK-NAV. Without it the board reports HOST_SILENT, and that is no fault of the board."""
        self.kit.frames['/dev/rk_nav'][0] = p.Heartbeat(faults=int(p.NavFaults.HOST_SILENT))
        results, _ = self.run_it()
        self.assertEqual(results['nav_board'][0], 'PASS', results['nav_board'])
        self.assertNotIn('HOST_SILENT', results['nav_board'][1])

    def test_leap_list(self):
        for day, word in ((0, 'ends in 100 days'), (101, 'has ended')):
            self.kit.clock = 1814140800 - (100 - day) * 86400
            result = self.run_it()[0]['clocks']
            self.assertEqual(result[0], 'PASS')
            self.assertIn(word, result[1])

    def test_empty_machine(self):
        """Nothing is there: every line is a fault, no traceback ends the run."""
        with tempfile.TemporaryDirectory() as d:
            k = selftest.Kit(d)
            k.run = lambda *w, **_: (127, 'not installed')
            k.sleep = lambda s: None
            k.port_open = lambda n: False
            r = selftest.test(k, out=io.StringIO())
        self.assertEqual({v[0] for v in r.values()}, {'FAIL'})
        self.assertFalse([v for v in r.values() if 'Error' in v[1]], r)


class Install(unittest.TestCase):
    """install.sh below another folder, with stand-ins for systemctl, modinfo and so on."""

    def setUp(self):
        self.dir = tempfile.TemporaryDirectory()
        self.addCleanup(self.dir.cleanup)
        self.root, self.bin = f'{self.dir.name}/r', f'{self.dir.name}/bin'
        os.makedirs(self.bin)
        self.enabled = {'chrony', 'nvfancontrol'}
        kernel = os.uname().release
        for name, code in {
                'systemctl': f'echo "$@" >>{self.dir.name}/calls; case $1 in is-enabled) grep -qx "$3" {self.dir.name}/enabled;; cat) ! grep -qx "$2" {self.dir.name}/gone;; esac',
                'udevadm': 'true', 'depmod': 'true', 'apt-get': f'echo apt-get $1 >>{self.dir.name}/calls; ! grep -qx "$1" {self.dir.name}/offline',
                'modinfo': 'cat $(dirname $3)/kernel',
                'ip': 'echo "2: enP1p1s0    inet 10.1.2.3/24 brd 10.1.2.255 scope global enP1p1s0"'}.items():
            with open(f'{self.bin}/{name}', 'w', encoding='ascii') as f:
                f.write(f'#!/bin/sh\n{code}\n')
            os.chmod(f'{self.bin}/{name}', 0o755)
        self.put('/../enabled', ''.join(f'{s}.service\n' for s in self.enabled))
        self.put('/../gone', '')
        self.put('/../offline', '')
        self.put('/etc/nv_tegra_release', '# R39 (release), REVISION: 2.0\n')
        self.put('/proc/device-tree/compatible', 'rk1,rk-car\n')
        self.put('/../ko/kernel', f'{kernel} SMP preempt\n')
        for m in ('rk_gmsl', 'rk_isx031'):
            self.put(f'/../ko/{m}.ko', m)
        self.before = self.files()

    def put(self, name, text, mode='w'):
        path = os.path.normpath(self.root + name) if name.startswith('/..') else self.root + name
        os.makedirs(os.path.dirname(path), exist_ok=True)
        with open(path, mode, encoding='ascii') as f:
            f.write(text)

    def text(self, name):
        with open(self.root + name, encoding='ascii') as f:
            return f.read()

    def calls(self):
        path = f'{self.dir.name}/calls'
        if not os.path.exists(path):
            return []
        with open(path, encoding='ascii') as f:
            lines = f.read().splitlines()
        os.unlink(path)
        return lines

    def files(self):
        return {os.path.relpath(f, self.root) for f in glob.glob(f'{self.root}/**', recursive=True) if os.path.isfile(f)}

    def run_it(self, *words, code=0, live=False, **env):
        env = {**{k: v for k, v in os.environ.items() if k != 'SSH_CONNECTION'}, 'PATH': f'{self.bin}:{os.environ["PATH"]}', **env}
        if live:
            env['RK1_LIVE'] = '1'
        r = subprocess.run([os.path.join(HOST, 'install.sh'), '--root', self.root, *words], env=env,
                           stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, check=False)
        self.assertEqual(r.returncode, code, r.stdout)
        return r.stdout

    def test_all(self):
        root = self.root
        self.assertIn('would run', self.run_it('--dry-run'))
        self.assertEqual(self.files(), self.before)
        self.put('/etc/chrony/rk1.conf', 'foreign\n')
        self.run_it()
        self.assertEqual(self.calls(), [])                  # --root leaves the running system alone
        have = self.files() - self.before
        want = {os.path.relpath(f, ROOT) for f in glob.glob(f'{ROOT}/**', recursive=True) if os.path.isfile(f) and not f.endswith('.pyc')}
        extra = {'usr/lib/rk1/rk_proto.py', 'usr/sbin/rk1-selftest', 'usr/sbin/rk1-switch', 'var/lib/rk1/installed',
                 'var/lib/rk1/original/etc/rk1/host.conf', 'etc/chrony/rk1.conf.before-rk1'}
        self.assertEqual(have, want | extra)
        for f in have:
            self.assertEqual(bool(os.stat(f'{root}/{f}').st_mode & stat.S_IXUSR), f in extra and 'sbin' in f or bool(f in want and os.access(f'{ROOT}/{f}', os.X_OK)), f)
        r = subprocess.run([sys.executable, '-B', f'{root}/usr/sbin/rk1-selftest', '--help'], stdout=subprocess.PIPE, text=True, check=True)
        self.assertIn('cameras', r.stdout)
        self.assertNotIn('stays', self.run_it())
        self.put('/etc/rk1/host.conf', '# mine\n', 'a')
        self.assertIn('stays', self.run_it())
        self.assertTrue(self.text('/etc/rk1/host.conf').endswith('# mine\n'))
        self.assertIn('180 s', self.run_it('--remove'))
        self.assertEqual(self.files() - self.before, {'etc/chrony/rk1.conf', 'etc/rk1/host.conf.saved'})
        self.assertEqual(self.text('/etc/chrony/rk1.conf'), 'foreign\n')
        self.assertTrue(self.text('/etc/rk1/host.conf.saved').endswith('# mine\n'))
        self.assertIn('host.conf.saved', self.run_it())

    def test_new_settings_replace_unchanged_old_ones(self):
        self.run_it()
        for name in ('/etc/rk1/host.conf', '/var/lib/rk1/original/etc/rk1/host.conf'):
            self.put(name, 'of an older version\n')
        self.assertNotIn('stays', self.run_it())
        self.assertIn('[power]', self.text('/etc/rk1/host.conf'))

    def test_wrong_modules_change_nothing(self):
        for name, text in (('/../ko/kernel', '5.15.0-tegra SMP\n'), ):
            self.put(name, text)
            self.assertIn('5.15.0-tegra', self.run_it('--modules', f'{self.dir.name}/ko', live=True, code=1))
            self.assertEqual((self.files(), [c for c in self.calls() if 'is-enabled' not in c]), (self.before, []))
        os.unlink(f'{self.dir.name}/ko/rk_isx031.ko')
        self.assertIn('rk_isx031.ko is missing', self.run_it('--modules', f'{self.dir.name}/ko', code=1))
        self.assertEqual(self.files(), self.before)

    def test_stop_in_the_middle(self):
        """The disk is full after some files. --remove still finds them all."""
        with open(f'{self.bin}/install', 'w', encoding='ascii') as f:
            f.write(f'#!/bin/sh\nn=$(cat {self.dir.name}/n 2>/dev/null || echo 0); echo $((n + 1)) >{self.dir.name}/n\n'
                    '[ $n -lt 12 ] || exit 1\nexec /usr/bin/install "$@"\n')
        os.chmod(f'{self.bin}/install', 0o755)
        self.run_it(code=1)
        self.assertGreater(len(self.files() - self.before), 8)
        self.run_it('--remove')
        self.assertEqual(self.files(), self.before)

    def test_services_and_modules(self):
        self.run_it('--modules', f'{self.dir.name}/ko', live=True)
        calls = self.calls()
        self.assertLess(calls.index('is-enabled --quiet chrony.service'), calls.index('apt-get update'))
        self.assertLess(calls.index('apt-get update'), calls.index('apt-get install'))
        self.assertIn('disable --now chrony.service', calls)
        self.assertEqual(calls[-1], 'start --no-block rk1-powerd.service')
        self.assertEqual(self.text('/var/lib/rk1/disabled'), 'chrony\nnvfancontrol\n')
        ko = {f for f in self.files() if f.endswith('.ko')}
        self.assertEqual(len(ko), 2)
        self.put('/../enabled', '')                 # a second run without --modules sees them off
        self.run_it('--no-packages', live=True)
        self.assertEqual(self.text('/var/lib/rk1/disabled'), 'chrony\nnvfancontrol\n')
        self.calls()
        text = self.run_it('--remove', live=True)
        self.assertIn('On again: chrony nvfancontrol.', text)
        self.assertEqual([c for c in self.calls() if c.startswith('enable')], ['enable chrony.service', 'enable nvfancontrol.service'])
        self.assertEqual(self.files(), self.before)

    def test_no_network(self):
        """apt-get fails. RK-PWR must get its host all the same, and nobody may miss that packages are missing."""
        self.put('/../offline', 'update\ninstall\n')
        text = self.run_it('--modules', f'{self.dir.name}/ko', live=True, code=1)
        self.assertIn('packages are missing', text)
        self.assertNotIn('Restart the kit', text)
        calls = self.calls()
        self.assertIn('apt-get install', calls)
        self.assertEqual(calls[-1], 'start --no-block rk1-powerd.service')
        want = {os.path.relpath(f, ROOT) for f in glob.glob(f'{ROOT}/**', recursive=True) if os.path.isfile(f) and not f.endswith('.pyc')}
        self.assertEqual(want - self.files(), set())
        self.assertEqual(self.text('/var/lib/rk1/disabled'), 'chrony\nnvfancontrol\n')
        self.assertNotIn('missing', self.run_it('--no-packages', live=True))
        self.assertFalse([c for c in self.calls() if c.startswith('apt-get')])
        self.put('/../offline', 'update\n')        # everything is there already: apt-get needs no network
        self.assertIn('Restart the kit', self.run_it(live=True))
        self.put('/../offline', '')
        self.assertIn('Restart the kit', self.run_it(live=True))

    def test_copy_without_the_protocol(self):
        """Only software/linux is on the USB stick. The dry run on the PC must find that."""
        shutil.copytree(HOST, f'{self.dir.name}/stick/software/linux/host', ignore=shutil.ignore_patterns('__pycache__'))
        script = f'{self.dir.name}/stick/software/linux/host/install.sh'
        for words in (['--dry-run'], []):
            r = subprocess.run([script, '--root', self.root, *words], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, check=False)
            self.assertEqual(r.returncode, 1, r.stdout)
            self.assertIn('Copy the whole folder roof_kit', r.stdout)
            self.assertNotIn('would run', r.stdout)
        self.assertEqual(self.files(), self.before)

    def test_clock_service_that_apt_replaced(self):
        self.put('/../enabled', 'systemd-timesyncd.service\n')
        self.run_it(live=True)
        self.put('/../gone', 'systemd-timesyncd.service\n')
        self.assertIn('On again: chrony.', self.run_it('--remove', live=True))
        self.assertIn('enable chrony.service', self.calls())

    def test_session_over_the_cabin_port(self):
        """Nobody may lock himself out without a warning."""
        device = f'{self.root}/sys/devices/platform/a808a10000.ethernet'
        os.makedirs(device)
        os.makedirs(f'{self.root}/sys/class/net/enP1p1s0')
        os.symlink(device, f'{self.root}/sys/class/net/enP1p1s0/device')
        ssh = {'SSH_CONNECTION': '10.1.2.9 50000 10.1.2.3 22'}
        text = self.run_it(live=True, code=1, **ssh)
        self.assertIn('192.168.61.1', text)
        self.assertIn('Nothing is changed', text)
        self.assertEqual(self.files(), self.before)
        # sudo takes the variable away. It is found in a program above.
        r = subprocess.run(['sh', '-c', 'env -u SSH_CONNECTION "$@"; code=$?; true; exit $code', 'sh', os.path.join(HOST, 'install.sh'), '--root', self.root],
                           env={**os.environ, **ssh, 'RK1_LIVE': '1', 'PATH': f'{self.bin}:{os.environ["PATH"]}'}, stdout=subprocess.PIPE, text=True,
                           stderr=subprocess.STDOUT, check=False)
        self.assertEqual((r.returncode, 'comes over this port' in r.stdout), (1, True), r.stdout)
        self.assertEqual(self.files(), self.before)
        self.assertIn('comes over this port', self.run_it('--cabin-port-ok', live=True, **ssh))
        self.run_it('--remove', live=True)
        self.assertNotIn('comes over', self.run_it(live=True, SSH_CONNECTION='192.168.55.100 50000 192.168.55.1 22'))

    def test_units(self):
        """Every service that install.sh switches on has a file, and the other way round."""
        with open(os.path.join(HOST, 'install.sh'), encoding='ascii') as f:
            listed = set(re.search(r'^units=\((.*)\)$', f.read(), re.M)[1].split())
        self.assertEqual(listed, {os.path.basename(u)[:-8] for u in glob.glob(f'{ROOT}/usr/lib/systemd/system/*.service')})


if __name__ == '__main__':
    unittest.main()
