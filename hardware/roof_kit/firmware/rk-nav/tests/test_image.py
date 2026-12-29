#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Runs boot loader and firmware as they go into the chip on the emulated board: test_image.py BUILD [full] [trigger] [update] [empty]. BUILD holds
rk-nav.bin, rk-nav-boot.bin, next/rk-nav.bin with another version and host/receiver.so. Ends with code 77 if the Python package unicorn is missing."""
import hashlib
import re
import struct
import subprocess
import sys
import tempfile
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
sys.dont_write_bytecode = True
sys.path[:0] = [str(HERE / 'tests'), str(HERE / 'tools')]
try:
    import board
except ImportError:
    print('SKIP the Python package unicorn is not installed')
    sys.exit(77)
import emulate                                                                       # noqa: E402
import rk_proto as rk                                                                # noqa: E402

RUN, DOWNLOAD, LOG = 0x08008000, 0x08040000, 0x0807D000
SIZE = 512 * 1024
REVISION = ord(re.search(r"RK_HW_REV\s+'(.)'", (HERE.parent / 'common/pins/rk_nav_pins.h').read_text())[1])
POWER_ON, SOFTWARE, WATCHDOG = 0x08000000, 0x10000000, 0x20000000                    # RCC_CSR
EVENT_UPDATE = 5                                                                     # rk.Event is the message, it hides the enum of the same name


class Host:
    seq = 0

    def __init__(self, chip, host_state=True):
        self.chip, self.rx, self.host_state = chip, rk.Receiver(), host_state
        self.frames = []

    def run(self, ms):
        """Runs the board. Returns the new frames."""
        first = len(self.frames)
        for _ in range(ms):
            if self.host_state and self.chip.ms % 1000 == 500:
                self.post(rk.HostState(state=1))
            self.chip.run(1)
            self.frames += self.rx.push(self.chip.take())
        assert self.rx.damaged == self.rx.lost == self.rx.other_version == 0, vars(self.rx)
        return self.frames[first:]

    def post(self, msg):
        Host.seq += 1
        self.chip.receive(rk.Frame(msg.ID, Host.seq, 0, msg.pack()).wire())

    def command(self, msg, ms=60):
        """Sends a command and returns the result of its ACK."""
        self.post(msg)
        seq = Host.seq                                                               # run sends HOST_STATE with the next one
        for _ in range(ms):
            for f in self.run(1):
                if f.type == rk.Ack.ID and f.message().acked_seq == seq:
                    return f.message().result
        raise AssertionError(f'no ACK for {msg}')

    def until(self, what, ms):
        for _ in range(ms):
            for f in self.run(1):
                if what(f):
                    return f.message()
        raise AssertionError('did not come within %d ms' % ms)

    def reset_to(self, flags=SOFTWARE, ms=300, **kw):
        """Runs into the reset and starts the chip again with the same flash and memory."""
        try:
            self.run(ms)
        except emulate.Reset:
            return self.restart(flags, **kw)
        raise AssertionError('no reset')

    def restart(self, flags, **kw):
        assert self.chip.unmapped is None
        return Host(board.Board(BOOT, self.chip.flash(), self.chip.sram(), reset_flags=flags, **kw), self.host_state)


def of(frames, cls):
    return [f.message() for f in frames if f.type == cls.ID]


def texts(frames):
    return [bytes(m.text).decode() for m in of(frames, rk.Log)]


def flash_with(app):
    return (BOOT.ljust(RUN - emulate.FLASH, b'\xff') + app).ljust(SIZE, b'\xff')


def signed(image, other_key=False):
    """Signs with tools/sign_image.py. It needs the package cryptography, which the Python of the emulator may not have."""
    tool = ['python3', '-B', str(HERE / 'tools' / 'sign_image.py')]
    with tempfile.TemporaryDirectory() as d:
        path = Path(d) / 'image.bin'
        path.write_bytes(image)
        key = ['--development']
        if other_key:
            subprocess.run(tool + ['--new-key', d + '/key.pem'], check=True, stdout=subprocess.DEVNULL)
            key = ['--key', d + '/key.pem']
        subprocess.run(tool + [str(path)] + key, check=True, stdout=subprocess.DEVNULL)
        return hashlib.sha256(image).digest(), Path(str(path) + '.sig').read_bytes()


def info(frames):
    return of(frames, rk.Info)[0]


def test_full(receiver):
    """From power on to a locked trigger, with the receiver and the IMU."""
    h = Host(board.Board(BOOT, flash_with(APP), receiver=receiver, reset_flags=POWER_ON))
    first = h.run(1500)
    i = info(first)
    assert (i.board, i.hw_rev, i.reset_cause, i.slot) == (1, REVISION, rk.ResetCause.POWER, rk.Slot.SLOT_RUN), i
    assert h.chip.start == RUN and h.chip.unmapped is None
    h.until(lambda f: f.type == rk.TimeStatus.ID and f.message().state == rk.TimeState.LOCKED, 40000)
    locked = h.chip.ms
    commands = receiver.lib_commands()
    assert commands >= 16000 and commands % 1000 == 0, commands
    h.run(3000)

    calls, chip = dict(h.chip.calls), h.chip
    begin, sample = chip.ms, chip.imu.sample
    chip.edges = [[], []]
    frames = h.run(5000)
    ms = chip.ms - begin
    imu = [f for f in frames if f.type == rk.Imu.ID]
    trig = [f for f in frames if f.type == rk.CamTrig.ID]
    beat, health, status = of(frames, rk.Heartbeat)[-1], of(frames, rk.NavHealth)[-1], of(frames, rk.TimeStatus)[-1]
    numbers = [f.message().sample for f in imu]
    assert numbers == list(range(numbers[0], numbers[0] + len(imu))) and abs(len(imu) - (chip.imu.sample - sample)) <= 1
    values = imu[-1].message()
    assert abs(values.accel[2] - 9.80665) < 0.01 and abs(values.gyro[2] - 2000 * 0.001065264 / 4) < 1e-6, values
    rise = [t for t, level in chip.edges[0] if level]
    fall = [t for t, level in chip.edges[0] if not level]
    assert abs(len(rise) - 150) <= 1 and len(trig) >= 148, (len(rise), len(trig))
    assert all(abs(b - a - 170000 * 1.00002) < 60 for a, b in zip(rise, fall)), 'pulse width'
    on_second = [min(rise, key=lambda t: abs(t - p)) - p for p in chip.pps[-4:]]
    error = max(abs(d) for d in on_second) / 0.17
    assert error < 100, on_second
    assert all(f.message().event_time for f in trig)
    difference = max(abs(f.time_ns - f.message().event_time) for f in trig)
    assert difference < 100, difference
    assert status.state == rk.TimeState.LOCKED and abs(status.oscillator_offset - 20000) < 300, status
    assert beat.faults & ~(1 << 17) == 0, rk.NavFaults(beat.faults)
    want = 1880 / 4096 * (1655 / 1504 * 3000) * 4096 / 4095 * 7.6667
    assert abs(health.input - want) < 30 and health.board_temperature == 2500, (health, want)
    assert health.imu_temperature == 4100 and 1 <= health.chip_temperature <= 9000 and health.receiver_temperature == 4100, health
    assert health.status & 0x0F == 0x0F, rk.NavStatus(health.status)
    assert health.cn0_main == 45, health
    assert of(frames, rk.GnssPvt)[-1].fix == rk.Fix.SINGLE and of(frames, rk.GnssHeading)[-1].mode == rk.HeadingMode.FIXED
    assert beat.stack_free > 2000 and chip.unmapped is None and chip.kicks > 100
    assert chip.pins['B', 9] == 0 and chip.pins['B', 13] == 0
    print(f'PASS cold start    loader, {commands // 1000} receiver commands, locked after {locked / 1000:.1f} s')
    print(f'PASS locked        {len(imu)} IMU samples without a gap, {len(rise)} trigger edges, first edge within {error:.0f} ns of the PPS, '
          f'receiver stamps within {difference} ns of the plan')
    print(f'                   {beat.stack_free} of 8192 bytes stack never used')
    rate = {n: (c - calls.get(n, 0)) * 1000 / ms for n, c in chip.calls.items()}
    chip.count(True)
    span = chip.ms
    h.run(1000)
    span, total = chip.ms - span, chip.instructions
    cost = chip.cost
    chip.count(False)
    names = {28: 'TIM2', 13: 'IMU burst end', 12: 'link sent', 37: 'link idle', 16: 'COM1 sent', 96: 'COM2 sent', -1: 'tick'}
    in_irq = 0
    print('                   interrupt       per second   instructions, mean and most')
    for number in sorted(cost):
        c = cost[number]
        in_irq += sum(c)
        print(f'                   {names.get(number - 16, number):15} {rate.get(number, 0):10.0f}   {sum(c) / len(c):6.0f} {max(c):6}')
    print(f'                   {in_irq / span / 1000:.2f} million instructions per second in interrupts, {total / span / 1000:.2f} in all, the chip has 170 million cycles')
    # tests/test_nav.c takes 2000 cycles for planning an edge, PULSE_MARGIN in src/pulse.h leaves 3400.
    assert 1000 < total / span < 60000 and 20 < max(cost[28 + 16]) < 1500
    return h


def test_trigger_off():
    """Off means low and quiet, and the frame numbers fit to the edges again after it. By command and by parameter."""
    h = Host(board.Board(BOOT, flash_with(APP), reset_flags=POWER_ON))
    h.run(1500)
    chip = h.chip
    rate = lambda hz: rk.ParamSet(param_id=rk.PARAMETERS['TRIGGER_RATE'][0], value_type=rk.ValueType.U32, value=hz)
    for wait in (0, 7, 14, 21, 28):                                                  # somewhere in the 33 ms between two edges
        for off, on in ((rk.TrigSet(enable=0, rate=30, width=1000), rk.TrigSet(enable=1, rate=30, width=1000)), (rate(0), rate(30))):
            h.run(wait)
            assert h.command(off, 400) == rk.Result.OK
            h.run(5)                                                                 # a pulse that is high ends as planned
            chip.edges = [[], []]
            h.run(500)
            assert chip.edges[0] == [] and chip.level[0] == 0, (wait, off, chip.edges[0], chip.level)
            h.frames.clear()
            assert h.command(on, 400) == rk.Result.OK
            h.run(200)
            rise = [t for t, level in chip.edges[0] if level]
            fall = [t for t, level in chip.edges[0] if not level]
            assert len(rise) >= 5 and all(abs(b - a - 170000) < 60 for a, b in zip(rise, fall)), (wait, on, chip.edges[0])
            h.run(35)
            first = chip.edges[0][0][0]
            trig = {f.message().frame: f.time_ns for f in h.frames if f.type == rk.CamTrig.ID}
            assert all(abs(trig[i] - trig[0] - (t - first) / 0.17) < 200 for i, t in enumerate(rise[:5])), (rise, trig)
    print('PASS trigger off   the pin is low and quiet, numbers begin at 0 with the first edge, 10 times')


def update(h, image, other_key=False, error=rk.FwError.NONE):
    """Sends an image like the module does and leaves the board before its restart. error: what the board says to it."""
    digest, signature = signed(image, other_key)
    assert h.command(rk.FwBegin(target=1, image_size=len(image), sha256=digest, signature=signature)) == rk.Result.OK
    h.until(lambda f: f.type == rk.FwStatus.ID and f.message().state == rk.FwState.RECEIVING, 4000)
    for at in range(0, len(image), 232):
        assert h.command(rk.FwData(at, image[at:at + 232])) == rk.Result.OK, at
    assert h.command(rk.FwEnd(rk.FwAction.VERIFY_AND_USE)) == rk.Result.OK
    m = h.until(lambda f: f.type == rk.FwStatus.ID and f.message().state in (rk.FwState.READY, rk.FwState.FAILED), 4000)
    assert (m.state, m.error) == (rk.FwState.FAILED if error else rk.FwState.READY, error), m


def service(h):
    assert h.command(rk.Service(mode=1, timeout_s=60, key=0x4B523153)) == rk.Result.OK


def running(h, version, slot, cause=None):
    i = info(h.run(60))
    assert (f'{i.fw_major}.{i.fw_minor}.{i.fw_patch}', i.slot) == (version, slot), i
    assert cause is None or i.reset_cause == cause, i


def test_update(receiver):
    h = Host(board.Board(BOOT, flash_with(APP), reset_flags=POWER_ON))
    running(h, '0.1.0', rk.Slot.SLOT_RUN)
    update(h, NEXT)
    assert h.command(rk.Reset(rk.ResetMode.NORMAL)) == 0
    h = h.reset_to(receiver=receiver)
    running(h, '0.2.0', rk.Slot.SLOT_TRIAL, rk.ResetCause.UPDATE)
    pages = len(h.chip.erases)
    assert h.chip.flash()[RUN - emulate.FLASH:][:len(NEXT)] == NEXT and h.chip.flash()[DOWNLOAD - emulate.FLASH:][:len(APP)] == APP
    h.until(lambda f: f.type == rk.Event.ID and f.message().code == EVENT_UPDATE, 60000)
    print(f'PASS update        version 0.2.0 over the link, {pages} page erases in the loader, confirmed after {h.chip.ms / 1000:.0f} s')
    assert h.command(rk.Reset(rk.ResetMode.NORMAL)) == 0
    h = h.reset_to()
    running(h, '0.2.0', rk.Slot.SLOT_RUN, rk.ResetCause.SOFTWARE)

    broken = bytearray(NEXT)
    at = (struct.unpack_from('<I', NEXT, 4)[0] & ~1) - RUN
    broken[at:at + 2] = b'\xfe\xe7'                                                  # a jump to itself as the first instruction
    update(h, bytes(broken))
    assert h.command(rk.Reset(rk.ResetMode.NORMAL)) == 0
    h = h.reset_to()
    for _ in range(3):
        h.chip.hang_us = 8000000
        try:
            h.run(1)
        except board.Hang:
            h = h.restart(WATCHDOG)                                                  # the loader has started the watchdog
        else:
            raise AssertionError('the broken image did not hang')
    running(h, '0.2.0', rk.Slot.SLOT_PREVIOUS, rk.ResetCause.WATCHDOG)
    print('PASS broken image  hangs at its first instruction, three trials, then the loader brings version 0.2.0 back')

    update(h, APP, error=rk.FwError.OLDER)
    print('PASS older image   version 0.1.0 is refused')
    service(h)
    update(h, APP, other_key=True)
    assert h.command(rk.Reset(rk.ResetMode.NORMAL)) == 0
    h = h.reset_to()
    running(h, '0.2.0', rk.Slot.SLOT_RUN)
    h.post(rk.Get(rk.FwStatus.ID, 0))
    s = of(h.run(30), rk.FwStatus)[-1]
    assert (s.state, s.error) == (rk.FwState.FAILED, rk.FwError.SIGNATURE), s
    print('PASS wrong key     the image is refused by the loader, version 0.2.0 goes on')

    assert h.command(rk.Reset(rk.ResetMode.BOOT_LOADER)) == 0
    h = h.reset_to()
    assert any('boot loader, waits' in t for t in texts(h.run(100))) and h.chip.start == emulate.FLASH
    update(h, APP, error=rk.FwError.OLDER)
    service(h)
    update(h, APP)
    assert h.command(rk.Reset(rk.ResetMode.NORMAL)) == 0
    h = h.reset_to()
    running(h, '0.1.0', rk.Slot.SLOT_TRIAL, rk.ResetCause.UPDATE)
    print('PASS loader mode   the loader refuses version 0.1.0 as well, and takes it in service mode')
    h.command(rk.Reset(rk.ResetMode.BOOT_LOADER))
    h = h.reset_to()
    h = h.reset_to(ms=61000)
    running(h, '0.1.0', rk.Slot.SLOT_TRIAL)
    print('PASS loader left   without a command it starts the firmware after 60 s')


def test_empty():
    h = Host(board.Board(BOOT, BOOT.ljust(SIZE, b'\xff'), reset_flags=POWER_ON))
    assert any('no good firmware' in t for t in texts(h.run(100)))
    h.run(70000)                                                                     # it stays, there is nothing to start
    update(h, APP)
    assert h.command(rk.Reset(rk.ResetMode.NORMAL)) == 0
    running(h.reset_to(), '0.1.0', rk.Slot.SLOT_TRIAL, rk.ResetCause.UPDATE)
    print('PASS empty chip    only the loader is there, it waits and takes the first firmware over the link')


def main():
    global BOOT, APP, NEXT
    build = Path(sys.argv[1])
    BOOT, APP = (build / 'rk-nav-boot.bin').read_bytes(), (build / 'rk-nav.bin').read_bytes()
    receiver = board.load_receiver(build / 'host' / 'receiver.so')
    NEXT = (build / 'next' / 'rk-nav.bin').read_bytes()
    parts = {'full': lambda: test_full(receiver), 'trigger': test_trigger_off, 'update': lambda: test_update(receiver), 'empty': test_empty}
    for part in sys.argv[2:] or parts:
        parts[part]()
    print('PASS test_image')


if __name__ == '__main__':
    main()
