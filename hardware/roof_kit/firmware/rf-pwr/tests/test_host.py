#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""host/rf-powerd against a simple RF-PWR, with a clock of its own."""
import importlib.machinery
import importlib.util
import struct
from pathlib import Path

path = str(Path(__file__).resolve().parents[1] / 'host/rf-powerd')
spec = importlib.util.spec_from_loader('powerd', importlib.machinery.SourceFileLoader('powerd', path))
P = importlib.util.module_from_spec(spec)
spec.loader.exec_module(P)


class Bus:
    """STATUS ten times per second. stop: list of (from, to) with the STOP flag."""
    def __init__(self, stop, broken=()):
        self.t, self.stop, self.broken, self.out, self.calls = 0.0, stop, broken, [], []

    def send(self, frame):
        if any(a <= self.t < b for a, b in self.broken):
            raise OSError('bus')
        can_id, n, data = struct.unpack(P.FRAME, frame)
        assert can_id == 0x6F2 and n == 2
        self.out.append((self.t, data[0]))

    def recv(self, _):
        self.t += 0.1
        if any(a <= self.t < b for a, b in self.broken):
            raise OSError('timeout')
        return struct.pack(P.FRAME, 0x6F0, 8, bytes([3, 0, 7 | 32 * any(a <= self.t < b for a, b in self.stop)]))

    def run(self, seconds):
        P.serve(self, lambda: self.calls.append(self.t), lambda: self.t, round(seconds * 10))
        return self


b = Bus([]).run(60)
assert not b.calls and 58 <= len(b.out) <= 61 and all(w == 1 for _, w in b.out)
b = Bus([(10, 13), (20, 24.5)]).run(60)                                              # two short stops
assert not b.calls
b = Bus([(10, 99)], broken=[(17, 30)]).run(60)
assert len(b.calls) == 1 and 15 <= b.calls[0] <= 15.3
assert all(w == (2 if t >= b.calls[0] else 1) for t, w in b.out) and b.out[-1][0] > 58
gaps = [y - x for (x, _), (y, _) in zip(b.out, b.out[1:]) if not 16 < x < 30]
assert max(gaps) < 1.3
print('rf-powerd: all tests passed')
