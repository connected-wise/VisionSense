#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Host tools and settings of the kit, tested without a kit.

The switch, the machine and the clocks are models in this file. They show that
the logic fits the documents. They do not show that the documents are right.
RK1_DTB names a board tree with all pins filled, for example the one that
"make -C dt check" leaves in dt/out/test.
"""
import configparser
import ctypes
import glob
import importlib.machinery
import importlib.util
import io
import json
import os
import re
import shutil
import stat
import subprocess
import sys
import tempfile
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
        src = os.environ.get('KERNEL', '/opt/avkit/nv/linux-noble')
        path = f'{src}/drivers/net/phy/micrel.c'
        if not os.path.exists(path):
            self.skipTest('no kernel source')
        with open(path, encoding='utf-8') as f:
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
        self.answers[('nvpmodel', '-q')] = (0, 'NV Power Mode: 70W\n1\n')
        os.makedirs(root + '/etc/rk1')
        shutil.copy(os.path.join(ROOT, 'etc/rk1/host.conf'), root + '/etc/rk1/')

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
        self.assertIn('17 passed, 0 failed, 0 not tested', text)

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
            ('power_board', 'SKIP', 'ROS', lambda k: k.busy.add('/dev/rk_pwr')),
            ('nav_board', 'FAIL', 'IMU messages', lambda k: k.frames['/dev/rk_nav'].__delitem__(slice(100, None))),
            ('nav_board', 'FAIL', 'PPS_MISSING', frames('/dev/rk_nav', 0, p.Heartbeat(faults=32))),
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
            ('clocks', 'FAIL', 'us off', answer(('chronyc', '-c', 'tracking'), 0, 'X,GNSS,1,1.0,-0.0021,0,0')),
            ('cameras', 'FAIL', 'camera 4 (RK-CAM4-B link 0): locking, has current', lambda k: k.put('/sys/bus/i2c/drivers/rk_gmsl/32-0027/link0/state', 'locking')),
            ('cameras', 'FAIL', 'camera 2: link is up, but no frames', answer(('cam', '2'), 124, '')),
            ('cameras', 'FAIL', 'camera 1: 15.00', answer(('cam', '1'), 0, '15.00 fps')),
            ('uplink', 'SKIP', 'no cable', lambda k: k.put('/sys/class/net/uplink0/carrier', 0)),
            ('module', 'FAIL', 'above', answer(('nvpmodel', '-q'), 0, 'NV Power Mode: MAXN\n0\n')),
            ('module', 'FAIL', '95 degC', lambda k: k.put('/sys/class/thermal/thermal_zone4/temp', 95000)),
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

    def test_empty_machine(self):
        """Nothing is there: every line is a fault, no traceback ends the run."""
        with tempfile.TemporaryDirectory() as d:
            k = selftest.Kit(d)
            k.run = lambda *w, **_: (127, 'not installed')
            k.sleep = lambda s: None
            r = selftest.test(k, out=io.StringIO())
        self.assertEqual({v[0] for v in r.values()}, {'FAIL'})
        self.assertFalse([v for v in r.values() if 'Error' in v[1]], r)


class Install(unittest.TestCase):
    def run_it(self, *words):
        r = subprocess.run([os.path.join(HOST, 'install.sh'), *words], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, check=False)
        self.assertEqual(r.returncode, 0, r.stdout)
        return r.stdout

    def test_all(self):
        with tempfile.TemporaryDirectory() as d:
            root = f'{d}/r'
            self.assertIn('would run', self.run_it('--dry-run', '--root', root))
            self.assertFalse(os.path.exists(root))
            os.makedirs(f'{root}/etc/chrony')
            with open(f'{root}/etc/chrony/rk1.conf', 'w', encoding='ascii') as f:
                f.write('foreign\n')
            self.run_it('--root', root)
            have = {os.path.relpath(f, root) for f in glob.glob(f'{root}/**', recursive=True) if os.path.isfile(f)}
            want = {os.path.relpath(f, ROOT) for f in glob.glob(f'{ROOT}/**', recursive=True) if os.path.isfile(f)}
            extra = {'usr/lib/rk1/rk_proto.py', 'usr/sbin/rk1-selftest', 'usr/sbin/rk1-switch', 'var/lib/rk1/installed', 'etc/chrony/rk1.conf.before-rk1'}
            self.assertEqual(have, want | extra)
            for f in have:
                self.assertEqual(bool(os.stat(f'{root}/{f}').st_mode & stat.S_IXUSR), f in extra and 'sbin' in f or bool(f in want and os.access(f'{ROOT}/{f}', os.X_OK)), f)
            r = subprocess.run([sys.executable, '-B', f'{root}/usr/sbin/rk1-selftest', '--help'], stdout=subprocess.PIPE, text=True, check=True)
            self.assertIn('cameras', r.stdout)
            with open(f'{root}/etc/rk1/host.conf', 'a', encoding='ascii') as f:
                f.write('# mine\n')
            self.assertIn('stays', self.run_it('--root', root))
            with open(f'{root}/etc/rk1/host.conf', encoding='ascii') as f:
                self.assertTrue(f.read().endswith('# mine\n'))
            self.run_it('--root', root, '--remove')
            left = {os.path.relpath(f, root) for f in glob.glob(f'{root}/**', recursive=True) if os.path.isfile(f)}
            self.assertEqual(left, {'etc/chrony/rk1.conf', 'etc/rk1/host.conf.new'})
            with open(f'{root}/etc/chrony/rk1.conf', encoding='ascii') as f:
                self.assertEqual(f.read(), 'foreign\n')

    def test_units(self):
        """Every service that install.sh switches on has a file, and the other way round."""
        with open(os.path.join(HOST, 'install.sh'), encoding='ascii') as f:
            listed = set(re.search(r'^units=\((.*)\)$', f.read(), re.M)[1].split())
        self.assertEqual(listed, {os.path.basename(u)[:-8] for u in glob.glob(f'{ROOT}/usr/lib/systemd/system/*.service')})


if __name__ == '__main__':
    unittest.main()
