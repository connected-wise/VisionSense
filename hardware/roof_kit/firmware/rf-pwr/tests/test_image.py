#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Starts the image in the emulator with a small model of converters, CAN and main switch. Ends with code 77 if the package unicorn is missing."""
import struct
import sys
from multiprocessing import Pool
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(HERE.parent / 'common/tools'))
try:
    import emulate
except ImportError:
    print('SKIP the Python package unicorn is not installed')
    sys.exit(77)

ADC, CAN, RAM = (0x50000000, 0x50000100, 0x50000400), 0x40006400, 0x4000A400
RXF0S, RXF0A, TXBAR = CAN + 0x90, CAN + 0x94, CAN + 0xCC
GPIOB_IDR, GPIOC_IDR = 0x48000410, 0x48000810
POWER, SOFTWARE, WATCHDOG = 1 << 27, 1 << 28, 1 << 29
VREF = 1500                                                                          # factory value, supply is 3.3 V here


class Board:
    def __init__(self, image, flags, on=False, **kw):
        self.battery, self.ign, self.i, self.on, self.on_ms = 12600, 0, 12000, on, 1000 if on else 0
        self.sent, self.rx, self.cuts = [], [], 0
        c = self.chip = emulate.Chip(image, reset_flags=flags, **kw)
        c.uc.mem_write(0x1FFF75AA, struct.pack('<H', VREF))
        for base in ADC:
            c.on_read[base] = lambda c, v: 0x41                                      # ready, list done
            c.on_read[base + 8] = lambda c, v: 0 if v & 2 else v & 0x7FFFFFF7
        c.on_read[ADC[0] + 0x80] = lambda c, v: self.step(self.i * .05 if self.on else 0)
        c.on_read[ADC[0] + 0x84] = lambda c, v: self.step(self.battery / 31)
        c.on_read[ADC[0] + 0x88] = lambda c, v: self.step(self.battery / 16 if self.on else 0)
        c.on_read[ADC[0] + 0x8C] = lambda c, v: round(VREF * 3000 / 3300)
        for k in (0, 8):
            c.on_read[ADC[1] + 0x80 + k] = lambda c, v: self.step(24000 / 16 if self.on_ms > 400 else 0)
            c.on_read[ADC[1] + 0x84 + k] = lambda c, v: self.step(min(self.ign / 4, 3400))
        for k in range(4):
            c.on_read[ADC[2] + 0x80 + 4 * k] = lambda c, v: 1300                     # 4.65 kOhm, 46 degrees
        c.on_read[GPIOB_IDR] = lambda c, v: (self.ign > 9300) << 2
        c.on_read[GPIOC_IDR] = lambda c, v: 1 << 14 | self.on << 15
        c.on_write[TXBAR] = self.send
        c.on_read[RXF0S] = lambda c, v: len(self.rx)
        c.on_write[RXF0A] = lambda c, v: self.rx.pop(0)
        c.on_read[RAM + 0xB0] = lambda c, v: self.rx[0][0] << 18
        c.on_read[RAM + 0xB4] = lambda c, v: 2 << 16
        c.on_read[RAM + 0xB8] = lambda c, v: self.rx[0][1]

    @staticmethod
    def step(mv):
        return min(4095, round(mv * 4095 / 3300))

    def send(self, chip, value):
        assert value == 1
        w = struct.unpack('<4I', chip.uc.mem_read(RAM + 0x278, 16))
        assert w[1] == 8 << 16
        self.sent.append((w[0] >> 18, struct.pack('<2I', *w[2:])))

    def run(self, ms, host=None):
        for _ in range(ms):
            if host is not None and self.chip.ms % 500 == 0:
                self.rx.append((0x6F2, host))
            self.chip.run(1)
            was, self.on = self.on, self.chip.pins.get(('B', 6), 0 if self.on else 1) == 0
            self.cuts += was and not self.on
            self.on_ms = self.on_ms + 1 if self.on else 0

    def status(self):
        d = [d for i, d in self.sent if i == 0x6F0][-1]
        return struct.unpack('<4B2H', d)


IMAGE = Path(sys.argv[1]).read_bytes()


def sleep():
    b = Board(IMAGE, POWER)
    b.run(1500)
    assert not b.on and b.status()[0] == 0 and abs(b.status()[4] - 1260) < 4, b.status()
    b.run(3000)                                                                      # goes to sleep after 2 s
    asleep = len(b.sent)
    b.run(3000)
    assert len(b.sent) == asleep, 'still talks'
    b.ign = 12600
    try:
        b.run(5)
        raise AssertionError('the ignition does not wake it')
    except emulate.Reset:
        pass


def start():
    b = Board(IMAGE, SOFTWARE)
    b.ign = 12600
    b.run(2900)
    assert not b.on and b.status()[0] == 1, b.status()
    b.run(1000)
    assert b.on and b.status()[0] == 3 and b.status()[5] == 1200, b.status()
    b.run(200)
    v = struct.unpack('<2H4B', [d for i, d in b.sent if i == 0x6F1][-1])
    assert abs(v[1] - 2400) < 4 and v[3] == 46, v
    n = len(b.sent)
    b.run(5000, host=1)
    assert 54 <= len(b.sent) - n <= 56 and b.status()[2] & 16 and b.cuts == 0
    assert b.chip.kicks > 8000


def reset_on_the_road():
    b2 = Board(IMAGE, WATCHDOG, on=True)
    b2.ign = 12600
    b2.run(300)
    assert b2.on and b2.cuts == 0 and b2.status()[0] == 3, b2.status()
    b2.ign = 0
    b2.run(1500, host=1)
    assert b2.status()[0] == 4 and b2.on
    b2.run(4000, host=2)
    assert b2.on
    b2.run(9000)
    assert b2.on
    b2.run(2000)
    assert not b2.on and b2.cuts == 1


def others():
    b3 = Board(IMAGE, WATCHDOG, on=False)                                            # reset while the switch is open
    b3.run(300)
    assert not b3.on and ('B', 6) in b3.chip.pins and b3.status()[0] == 0
    b4 = Board(IMAGE, POWER, crystal=False)
    b4.ign = 12600
    b4.run(3600)
    assert b4.on


def run(test):
    test()


if __name__ == '__main__':
    with Pool(4) as pool:
        pool.map(run, (sleep, start, reset_on_the_road, others), 1)
    print('rf-pwr: image starts, sleeps, wakes up, switches, talks and stops as planned')

