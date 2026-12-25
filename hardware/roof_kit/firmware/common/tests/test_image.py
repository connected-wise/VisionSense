#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Starts a base image in the emulator and talks to it like the module: test_image.py IMAGE.bin. Ends with code 77 if the package unicorn is missing."""
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(HERE / 'tools'), str(HERE.parent / 'protocol' / 'python')]
try:
    import emulate
except ImportError:
    print('SKIP the Python package unicorn is not installed')
    sys.exit(77)
import rk_proto as rk                                                                # noqa: E402
from fw_image import read_image                                                      # noqa: E402

ID = {cls.__name__: number for number, cls in rk.MESSAGES.items()}
seq = 0


class Host:
    def __init__(self, chip):
        self.chip, self.rx = chip, rk.Receiver()

    def run(self, ms):
        """Runs the board and returns its messages as (name, message)."""
        out = []
        for _ in range(ms):
            self.chip.run(1)
            out += [(type(f.message()).__name__, f.message()) for f in self.rx.push(self.chip.take())]
        assert self.rx.damaged == self.rx.lost == self.rx.other_version == 0
        return out

    def send(self, msg, ms=20):
        global seq
        seq += 1
        self.chip.receive(rk.Frame(ID[type(msg).__name__], seq, 0, msg.pack()).wire())
        return self.run(ms)

    def command(self, msg, ms=40):
        acks = [m for name, m in self.send(msg, ms) if name == 'Ack' and m.acked_seq == seq]
        assert len(acks) == 1, acks
        return acks[0].result


def names(messages):
    return [name for name, _ in messages]


def main():
    image = Path(sys.argv[1]).read_bytes()
    info = read_image(sys.argv[1])
    start = int(info['start'], 16)

    def new_chip(*args, **kwargs):
        return emulate.Chip(image, *args, start=start, **kwargs)
    limits = rk.PARAMETERS

    chip = new_chip()
    host = Host(chip)
    first = host.run(3100)
    got = [m for name, m in first if name == 'Info'][0]
    assert (got.board, f'{got.fw_major}.{got.fw_minor}.{got.fw_patch}', f'{got.build_id:08x}') == (info['board'], info['version'], info['build_id'])
    assert got.schema == rk.SCHEMA and bytes(got.uid) == bytes(range(1, 13)) and got.reset_cause == 1, got
    beats = [m for name, m in first if name == 'Heartbeat']
    events = [m for name, m in first if name == 'Event']
    assert len(beats) in (3, 4) and beats[0].faults == 0 and beats[-1].uptime_ms - beats[0].uptime_ms == 1000 * (len(beats) - 1), beats
    assert [e.code for e in events] == [1] and events[0].index == 1
    assert beats[-1].stack_free > 4096, beats[-1].stack_free
    assert chip.kicks > 50 and chip.unmapped is None
    print(f'PASS start         INFO, {len(beats)} heartbeats, start event, {beats[-1].stack_free} of 8192 bytes stack never used')

    known = {}
    for name, (ident, kind, *_rest) in limits.items():
        for reply, m in host.send(rk.Get(ID['ParamValue'], ident), 10):
            if reply == 'ParamValue':
                known[name] = m
    assert known and all(m.stored == 1 and abs(rk.param_value(limits[n][1], m.value) - limits[n][2]) <= 1e-6 * abs(limits[n][2]) for n, m in known.items())
    name = next(n for n in known if limits[n][2] != limits[n][4])
    ident, kind, default, low, high = limits[name][:5]
    code = known[name].value_type
    assert host.command(rk.ParamSet(ident, code, 1, rk.param_bits(kind, high))) == 0
    assert host.command(rk.ParamSet(0xFFF0, 0, 0, 0)) == 1
    assert chip.erases == [240], chip.erases                                         # 0x08078000 is page 240
    print(f'PASS parameters    {len(known)} read, {name} set and stored in page 240')

    chip.receive(bytes(range(256)) * 4)
    chip.receive(b'\0')
    t = [m for n, m in host.send(rk.TimeReq(12345)) if n == 'TimeResp'][0]
    assert t.t1 == 12345 and 0 < t.t2 <= t.t3 <= chip.ms * 1000000 + 999999, t
    print('PASS time          TIME_RESP after 1 KB of noise')

    assert host.command(rk.Reset(1), 40) == 0
    try:
        host.run(200)
    except emulate.Reset:
        pass
    else:
        raise AssertionError('no reset')
    chip2 = new_chip(chip.flash(), chip.sram(), reset_flags=0x10000000)
    host2 = Host(chip2)
    first = host2.run(100)
    assert [m for n, m in first if n == 'Info'][0].reset_cause == 3
    assert [(m.index, m.start, m.code) for n, m in first if n == 'Event'][0][1:] == (2, 1)
    v = [m for n, m in host2.send(rk.Get(ID['ParamValue'], ident)) if n == 'ParamValue'][0]
    assert v.value == rk.param_bits(kind, high)
    print('PASS restart       cause SOFTWARE, second start in the event log, parameter kept')

    chip3 = new_chip(crystal=False)
    first = Host(chip3).run(1500)
    assert 8 in [m.code for n, m in first if n == 'Event'] and [m for n, m in first if n == 'Heartbeat'][-1].faults == 1 << 24
    print('PASS no crystal    runs from the internal oscillator, CLOCK fault and event 8')

    chip4 = new_chip()
    Host(chip4).run(50)
    chip4.handler(3)
    assert chip4.reset
    chip5 = new_chip(chip4.flash(), chip4.sram(), reset_flags=0x10000000)
    first = Host(chip5).run(100)
    assert [m for n, m in first if n == 'Info'][0].reset_cause == 8 and 2 in [m.code for n, m in first if n == 'Event']
    assert any(n == 'Log' and bytes(m.text).startswith(b'crash 1 pc') for n, m in first)
    print('PASS hard fault    record survives the reset, CRASH event and log line')


if __name__ == '__main__':
    main()
