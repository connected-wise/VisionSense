#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Runs the real images in a processor emulator: test_images.py BUILD [name of a test]. Ends with code 77 if the package unicorn is
missing. See board.py for what this proves and what not."""
import hashlib
import re
import struct
import sys
import time
from pathlib import Path

HERE = Path(__file__).resolve().parent
try:
    import board
except ImportError as e:
    print('SKIP', e)
    sys.exit(77)
import emulate                                                                        # noqa: E402
import rk_proto as rk                                                                 # noqa: E402

sys.path.insert(0, str(HERE.parent / 'tools'))
RUN, SLOT, FLASH = 0x8000, 112 * 1024, 512 * 1024
BUILD = Path(sys.argv[1])
factory = (BUILD / 'rk-pwr-factory.bin').read_bytes()
program = (BUILD / 'rk-pwr.bin').read_bytes()
REVISION = ord(re.search(r"RK_HW_REV\s+'(.)'", (HERE.parents[1] / 'common/pins/rk_pwr_pins.h').read_text())[1])


def flash_of(data):
    return data.ljust(FLASH, b'\xff')


def running(kit):
    """From power on to the running kit."""
    kit.until(lambda: kit.chip.en_main, 400)
    kit.until(lambda: kit.plant.carrier, 12000)
    kit.host = True
    kit.until(lambda: kit.chip.sup_ok, 12000)


def test_start():
    kit = board.Kit(flash_of(factory))
    first = kit.until(lambda: kit.chip.en_main, 400)
    assert kit.chip.start == 0x08008000, 'the program runs behind the boot loader'
    carrier = kit.until(lambda: kit.plant.carrier, 12000)
    kit.host = True
    ready = kit.until(lambda: kit.chip.sup_ok, 12000)
    kit.run(1500)
    s, info, rails = kit.state['PwrState'], kit.state['Info'], kit.state['PwrRails']
    assert not kit.resets and s.state == rk.PowerState.RUNNING and s.faults == 0, (kit.resets, s)
    assert info.slot == rk.Slot.SLOT_RUN and info.reset_cause == rk.ResetCause.POWER and info.schema == rk.SCHEMA and info.hw_rev == REVISION, info
    assert abs(rails.battery - 1260) < 6 and abs(rails.bus - 23470) < 60, rails
    assert kit.plant.regs[0][2] & 0x3FF == 0x3F9 and kit.plant.regs[2][2] & 4 == 0, 'sensors on, CAN transceiver in normal mode'
    assert abs(kit.state['PwrThermal'].chip - 4540) < 100, kit.state['PwrThermal']      # 990 counts, 1036 at 30 C and 1378 at 130 C
    beat = kit.state['Heartbeat']
    assert beat.stack_free > 2048, beat
    assert kit.chip.unmapped is None and kit.rx.damaged == 0
    ticks = [kit.chip.count(lambda: kit.chip.handler(16 + board.IRQ_TIM6)) for _ in range(64)]
    print(f'     EN_MAIN after {first} ms, carrier after {first + carrier} ms, motion permitted after {first + carrier + ready} ms')
    print(f'     control tick: {sum(ticks) // len(ticks)} instructions on average, {max(ticks)} at most. {beat.stack_free} of 8192 bytes stack never used')
    return kit


def test_restart():
    """Resets while the kit runs. EN_MAIN must be high again long before the 0.7 s of EN_HOLD are over, and nothing else may change."""
    kit = test_start()
    for name, flags in (('watchdog', board.WATCHDOG), ('software', board.SOFTWARE), ('pin', board.PIN)):
        levels, edges = kit.plant.regs[0][2], len(kit.plant.car_edges)
        kit.again(flags)
        n = [0]

        def until_high():
            while not kit.chip.en_main and n[0] < 20000:
                kit.chip._steps(20)
                n[0] += 20
        until_high()
        assert n[0] < 10000, n                                                         # 1.3 ms at 16 MHz with 2 cycles each
        kit.run(5000)
        assert kit.chip.en_main and len(kit.plant.car_edges) == edges and kit.plant.regs[0][2] == levels, (hex(kit.plant.regs[0][2]), hex(levels))
        assert kit.chip.sup_ok and kit.state['PwrState'].faults == 0, kit.state['PwrState']
        assert kit.state['Info'].reset_cause == {'watchdog': 4, 'software': 3, 'pin': 2}[name], kit.state['Info']
        print(f'     {name} reset: EN_MAIN high again after {n[0]} instructions, about {n[0] // 8} us at 16 MHz with 2 cycles each. Carrier and sensors stayed on')
    assert kit.plant.en_edges == kit.plant.en_edges[:1]


def test_dip():
    """The supply of the processor dips. The flag says power on, but the SRAM can still hold the record of the running kit."""
    for lost, pwr_en in ((True, True), (False, True), (False, False)):
        kit = board.Kit(flash_of(factory))
        running(kit)
        kit.run(500)
        kit.host = False
        kit.plant.dip()
        kit.plant.pwr_en = pwr_en
        kit.state.clear()
        kit.again(board.POWER, cut=lost)
        name = f'dip, SRAM {"lost" if lost else "kept"}, PWR_EN {"high" if pwr_en else "low"}'
        kit.run(50)
        assert not kit.chip.en_main, name                                              # the start needs 50 ms of a stable wish
        if pwr_en:
            at = 50 + kit.until(lambda: kit.chip.en_main, 400)
            carrier = at + kit.until(lambda: kit.plant.carrier, 12000)
            assert carrier > 10000, (name, carrier)
            print(f'     {name}: EN_MAIN after {at} ms, carrier after {carrier} ms')
        else:
            kit.run(5000)
            assert not kit.chip.en_main, name
            print(f'     {name}: stays off')
        kit.run(1500)
        assert kit.state['Info'].reset_cause == rk.ResetCause.POWER, (name, kit.state['Info'])


def test_stop_loop():
    kit = board.Kit(flash_of(factory))
    kit.plant.loop = True
    running(kit)
    kit.run(500)
    assert kit.chip.sup_ok and kit.state['PwrState'].inputs & rk.PowerInputs.LOOP_SEEN
    kit.plant.loop = False
    ms = kit.until(lambda: not kit.chip.sup_ok, 200)
    kit.run(1500)
    assert not kit.chip.sup_ok and kit.plant.carrier and kit.chip.en_main, 'the button stops the motion, not the computer'
    kit.plant.loop = True
    kit.until(lambda: kit.chip.sup_ok, 3000)
    kit.host = False
    lost = kit.until(lambda: not kit.chip.sup_ok, 12000)
    print(f'     stop button: motion permitted output low after {ms} ms. Heartbeat lost: low after {lost} ms')


def patched(minor, broken=False):
    """The same program with another version in its header, signed again. INFO still shows the version from the build.
    broken: it stops in an endless loop right after the reset."""
    import image as tool
    p = bytearray(program)
    p[0x206] = minor
    if broken:
        at = struct.unpack_from('<I', p, 4)[0] - 1 - 0x08008000
        p[at:at + 2] = b'\xfe\xe7'                                                     # b .
    p = bytes(p)
    return p, tool.sign(p, tool.development_key())


def version(kit):
    return kit.chip.flash()[RUN + 0x206]


KEY = 0x4B523153


def download(kit, image, signature, can=False, error=rk.FwError.NONE):
    begin = rk.FwBegin(target=rk.Board.PWR, image_size=len(image), sha256=list(hashlib.sha256(image).digest()), signature=list(signature))
    assert kit.command(begin, can) == 0
    kit.until(lambda: kit.state.get('FwStatus') and kit.state['FwStatus'].state == rk.FwState.RECEIVING, 3000)
    for at in range(0, len(image), 192):
        assert kit.command(rk.FwData(offset=at, data=image[at:at + 192]), can) == 0, at
    assert kit.command(rk.FwEnd(action=1), can) == 0
    kit.until(lambda: kit.state['FwStatus'].state in (rk.FwState.READY, rk.FwState.FAILED), 5000)
    s = kit.state['FwStatus']
    assert (s.state, s.error) == (rk.FwState.FAILED if error else rk.FwState.READY, error), s


def test_update():
    kit = board.Kit(flash_of(factory))
    running(kit)
    image, signature = patched(7)
    download(kit, image, signature)
    levels = kit.plant.regs[0][2]
    assert kit.command(rk.Reset(mode=1)) == 0
    kit.run(4000)
    info = kit.state['Info']
    assert version(kit) == 7 and info.slot == rk.Slot.SLOT_TRIAL and info.reset_cause == rk.ResetCause.UPDATE, info
    assert len(kit.resets) == 2 and len(kit.plant.en_edges) == 1 and len(kit.plant.car_edges) == 1 and kit.plant.regs[0][2] == levels
    kit.run(31000)
    assert any(name == 'uart' and type(m).__name__ == 'Event' and m.code == 5 and m.value == 1 for name, m in kit.seen), 'confirmed'
    kit.again(board.WATCHDOG)
    kit.run(3000)
    assert kit.state['Info'].slot == rk.Slot.SLOT_RUN and version(kit) == 7
    print('     new program over the UART, 2 resets, bus and carrier stayed on, confirmed after 30 s')

    image, signature = patched(8, broken=True)
    download(kit, image, signature)
    kit.run(1100)
    print(f"     {kit.state['Heartbeat'].stack_free} of 8192 bytes stack never used, with a signature check")
    before = len(kit.resets)
    kit.say(rk.Reset(mode=1))
    kit.run(200)
    kit.until(lambda: kit.chip.start == 0x08008000 and version(kit) == 7 and kit.chip.uart_pins, 20000)
    kit.run(3000)
    info = kit.state['Info']
    assert version(kit) == 7 and info.slot == rk.Slot.SLOT_PREVIOUS, info
    print(f'     a program that hangs: back to the old one after {len(kit.resets) - before} resets, bus {"stayed on" if len(kit.plant.en_edges) == 1 else "went off once, as planned after more than 3 resets"}')

    kit.until(lambda: kit.chip.sup_ok, 20000)
    image, signature = patched(6)
    download(kit, image, signature, error=rk.FwError.OLDER)
    assert kit.command(rk.Service(mode=1, timeout_s=60, key=KEY)) == 0
    download(kit, image, signature)
    kit.say(rk.Reset(mode=1))
    kit.run(200)
    kit.until(lambda: kit.chip.start == 0x08008000 and version(kit) == 6, 20000)
    kit.run(3000)
    assert kit.state['Info'].slot == rk.Slot.SLOT_TRIAL, kit.state['Info']
    print('     an older program: refused, taken in service mode')


def test_recovery():
    """Only the boot loader is there. A program comes over the service bus."""
    kit = board.Kit(flash_of(factory[:RUN]))
    kit.run(1500)
    assert kit.chip.start == 0x08000000 and not kit.chip.en_main and not kit.chip.uart_pins
    assert kit.state['Info'].slot == rk.Slot.NO_LOADER and kit.state['Info'].hw_rev == REVISION and kit.plant.regs[2][2] & 4 == 0, kit.state
    image, signature = patched(9)
    download(kit, image, signature, can=True)
    assert kit.command(rk.Service(mode=1, timeout_s=10, key=KEY), can=True) == 0
    assert kit.command(rk.Reset(mode=1), can=True) == 0
    kit.until(lambda: kit.chip.start == 0x08008000 and kit.chip.en_main, 6000)
    print('     empty board: program over the service bus, then a normal start')


def switch_off(kit):
    kit.plant.pwr_en = False
    kit.until(lambda: kit.state['PwrState'].state == rk.PowerState.STOPPING, 3000)
    kit.host = False
    kit.until(lambda: not kit.chip.en_main, 90000)
    asleep(kit)


def asleep(kit):
    kit.until(lambda: kit.chip.read(board.SCR) & 4 or kit.chip.read(0x40007000) & 7 == 1, 90000)
    kit.run(200)


def test_trial_and_bus():
    """A program on trial, then the kit goes off. Frames on the service bus wake the board up. That is no try, so the new program stays."""
    kit = board.Kit(flash_of(factory))
    running(kit)
    download(kit, *patched(7))
    assert kit.command(rk.Reset(mode=1)) == 0
    kit.run(4000)
    assert kit.state['Info'].slot == rk.Slot.SLOT_TRIAL and version(kit) == 7
    switch_off(kit)
    for _ in range(3):
        before = len(kit.resets)
        del kit.state['Info']
        kit.chip.exti |= 1 << 11
        kit.run(300)
        assert len(kit.resets) == before + 1 and not kit.chip.en_main
        assert version(kit) == 7 and kit.state['Info'].slot == rk.Slot.SLOT_TRIAL, kit.state['Info']
        asleep(kit)
    print('     3 frames for a sleeping board with a program on trial: the new program stays')


def test_sleep():
    kit = board.Kit(flash_of(factory))
    running(kit)
    switch_off(kit)
    assert kit.plant.stop_mode_levels == (0x7000, 0x14), [hex(v) for v in kit.plant.stop_mode_levels]
    assert not kit.resets and not kit.chip.en_main and not kit.chip.uart_pins and not kit.chip.sup_ok
    kicks = kit.chip.kicks
    kit.chip.exti |= 1 << 20
    kit.run(3)
    assert kit.chip.kicks > kicks and not kit.resets, 'the timer wakes it up, nothing to do'
    kit.plant.pwr_en = True
    kit.chip.exti |= 1 << 9
    kit.run(50)
    assert len(kit.resets) == 1
    kit.until(lambda: kit.chip.en_main, 1000)
    print('     PWR_EN low: shutdown, all outputs off, Stop mode. PWR_EN high: starts again')


class Wire:
    """The emulated board as a link for tools/service.py."""

    def __init__(self, kit, can):
        self.kit, self.uart, self.at = kit, not can, len(kit.seen)

    def write(self, frame):
        if not self.uart:
            self.kit.chip.send_can(frame)
        elif self.kit.chip.read(emulate.CH1) & 1:
            self.kit.chip.receive(frame.wire())

    def read(self, seconds):
        self.kit.run(round(seconds * 1000))
        new, self.at = self.kit.seen[self.at:], len(self.kit.seen)
        return [Got(m) for name, m in new if name == ('uart' if self.uart else 'can')]

    def now(self):
        return self.kit.plant.time / 1000


class Got:
    def __init__(self, m):
        self.message = lambda: m


def test_hold():
    """The service hold with a module in recovery mode, asked for with tools/service.py over the service bus and over the UART."""
    import service

    def held():
        s = kit.state['PwrState']
        assert kit.plant.regs[0][2] & 0x3FF == 0 and not kit.chip.sup_ok and kit.chip.en_main and kit.plant.carrier, hex(kit.plant.regs[0][2])
        return s.state == rk.PowerState.SERVICE_HOLD and s.faults == 0

    kit = board.Kit(flash_of(factory))
    kit.plant.recovery, kit.plant.pwr_en = True, False
    kit.run(1500)
    assert kit.command(rk.ServiceHold(action=1), can=True) == rk.Result.NOT_ALLOWED
    said, tool = [], service.Board(Wire(kit, can=True))

    def say(line):
        said.append(line)
        kit.plant.pwr_en = True                                                        # the person switches the kit on
    assert service.hold(tool, say).step >= 3 and kit.plant.carrier and len(said) == 2 and said[0].startswith('asked'), said
    kit.run(15000)                                                                     # without the hold the carrier goes off after 11 s
    left = kit.state['PwrState'].timer
    assert held() and 7170 < left < 7186, kit.state['PwrState']                        # it counts from the start of the bus
    kit.again(board.WATCHDOG)
    kit.run(15000)
    assert held() and left - 18 < kit.state['PwrState'].timer < left - 13 and len(kit.plant.car_edges) == len(kit.plant.en_edges) == 1, kit.state['PwrState']
    assert kit.command(rk.ServiceHold(action=0), can=True) == rk.Result.NOT_ALLOWED, 'the reset has closed the service mode'
    service.channel(tool, 3, True, say)
    kit.run(100)
    assert kit.plant.regs[0][2] & 0x3FF == 8
    service.end(tool, say)
    kit.plant.recovery = False
    kit.until(lambda: not kit.chip.en_main, 90000)
    kit.until(lambda: kit.plant.carrier, 20000)
    kit.host = True
    kit.until(lambda: kit.chip.sup_ok, 12000)
    kit.run(1500)
    assert kit.state['PwrState'].state == rk.PowerState.RUNNING and kit.plant.regs[0][2] & 0x3FF == 0x3F9, kit.state['PwrState']
    print('     over the bus: 30 s with a module that is silent and draws 50 mA, a watchdog reset in it, END, then a normal start')

    kit = board.Kit(flash_of(factory))
    kit.plant.recovery = True
    tool = service.Board(Wire(kit, can=False))
    service.hold(tool, say)                                                            # sends until the carrier is on
    kit.run(15000)
    assert service.status(tool).state == rk.PowerState.SERVICE_HOLD
    assert held()
    kit.plant.dip()                                                                    # the supply ends it, also when the SRAM keeps its contents
    kit.again(board.POWER)
    kit.run(1500)
    assert kit.state['PwrState'].state != rk.PowerState.SERVICE_HOLD, kit.state['PwrState']
    print('     over the UART: asked for with the carrier on, ended by a dip of the supply')


def test_no_crystal():
    kit = board.Kit(flash_of(factory), crystal=False)
    kit.until(lambda: kit.plant.carrier, 13000)
    kit.host = True
    kit.run(9000)
    s = kit.state['PwrState']
    assert s.state == rk.PowerState.RUNNING and s.faults == rk.PowerFaults.CLOCK and not kit.chip.sup_ok, s
    print('     dead crystal: the kit runs from the internal oscillator with fault CLOCK, motion is not permitted')


def test_bringup():
    image = (BUILD / 'rk-pwr-bringup.bin').read_bytes()
    kit = board.Kit(flash_of(image), image=image)
    text = bytearray()

    def run(ms):
        for _ in range(ms):
            kit.chip.run(1)
            text.extend(kit.chip.take())

    def ask(line, ms=60):
        text.clear()
        kit.chip.receive(line.encode() + b'\r')
        run(ms)
        return text.decode()
    run(600)
    assert 'Type help' in text.decode() and not kit.chip.en_main and kit.plant.regs[0][2] & 0x7FFF == 0x7000, text
    assert 'bus is not up' in ask('car 1') and 'bus is not up' in ask('ch 3 1')
    assert 'V_BAT 12' in ask('s') and '20: answers' in ask('exp')
    assert 'ok' in ask('sync 1') and 'ok' in ask('en 1', 100) and kit.chip.en_main and kit.plant.bus > 23
    assert 'only with the carrier' in ask('ch 8 1')
    assert 'ok' in ask('car 1') and kit.plant.carrier and 'ok' in ask('ch 8 1') and 'ok' in ask('ch 0 1')
    assert 'carrier' in ask('i') and '40.' in ask('t')
    kit.plant.temperature = 97.0
    run(50)
    assert 'ALL OFF: 95 C' in text.decode() and not kit.chip.en_main and not kit.plant.carrier
    kit.plant.temperature = 40.0
    run(20)
    assert 'unlocked' in ask('en 1') and 'ok' in ask('en 1')
    for flag, text_of in ((1 << 25, 'reset 7 (option bytes)'), (board.POWER, 'reset 1 (power)'), (board.WATCHDOG, 'reset 4 (watchdog)')):
        text.clear()
        kit.again(flag)
        run(600)
        assert text_of in text.decode(), text
    kit.plant.battery = 32.0
    assert 'ok' in ask('off') and 'not between' in ask('en 1')
    assert 'not understood' in ask('ch 12 1') and 'not understood' in ask('fan 0 900') and 'not understood' in ask('foo')
    assert kit.chip.unmapped is None
    print('     console, interlocks, cut at 95 C')


def main():
    tests = [test_restart, test_dip, test_stop_loop, test_update, test_trial_and_bus, test_recovery, test_hold, test_sleep, test_no_crystal, test_bringup]
    if len(sys.argv) > 2 and sys.argv[2] not in [t.__name__ for t in tests]:
        sys.exit('no such test: ' + sys.argv[2])
    for test in tests:
        if len(sys.argv) > 2 and test.__name__ != sys.argv[2]:
            continue
        start = time.time()
        test()
        print(f'PASS {test.__name__} ({time.time() - start:.0f} s)', flush=True)


if __name__ == '__main__':
    main()
