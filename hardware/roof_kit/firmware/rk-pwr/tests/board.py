# SPDX-License-Identifier: Apache-2.0
"""RK-PWR for the processor emulator of ../common/tools/emulate.py: the converters, I2C with the three expanders, the timer of the control
tick, CAN FD, the watchdog and a rough model of the power parts. The registers act as the firmware expects them, written from the same
knowledge, so this proves the program flow and the pin use. It does not prove that the expectations about the chip are right."""
import math
import struct
import sys
from pathlib import Path

FIRMWARE = Path(__file__).resolve().parents[2]
sys.path[:0] = [str(FIRMWARE / 'common' / 'tools'), str(FIRMWARE / 'protocol' / 'python')]
import emulate                                                                        # noqa: E402
import rk_proto as rk                                                                 # noqa: E402
from unicorn import UC_HOOK_CODE                                                      # noqa: E402
from unicorn.arm_const import UC_ARM_REG_LR, UC_ARM_REG_PRIMASK, UC_ARM_REG_SP, UC_ARM_REG_XPSR                                      # noqa: E402

ID = {cls.__name__: number for number, cls in rk.MESSAGES.items()}
SOFTWARE, WATCHDOG, POWER, PIN = 0x10000000, 0x20000000, 0x08000000, 0x04000000        # flags in RCC_CSR
GPIOA, GPIOB, GPIOC = 0x48000000, 0x48000400, 0x48000800
ADC = (0x50000000, 0x50000100, 0x50000400)
I2C, FDCAN, CANRAM, TIM2, TIM6, EXTI, RTC = 0x40005400, 0x40006400, 0x4000A400, 0x40000000, 0x40001000, 0x40010400, 0x40002800
NVIC_ISER, NVIC_ICER, VTOR, SCR = 0xE000E100, 0xE000E180, 0xE000ED08, 0xE000ED10
IRQ_CAN, IRQ_TIM6 = 21, 54
MONITORS = (1174.2, 1174.2, 1174.2) + (2356.2,) * 5 + (926.3, 926.3, 2356.2, 2356.2, 100.0, 300.0, 300.0, 37.5)   # uV per mA
WATCHDOG_MS = 500


def counts(volt):
    return max(0, min(4095, round(volt / 3.3 * 4095)))


class Plant:
    """What lives on when the processor resets."""

    def __init__(self):
        self.battery, self.pwr_en, self.temperature = 12.6, True, 40.0
        self.bus, self.en_low, self.car_ms, self.time = 0.0, 1000, 0, 0
        self.regs = [{0: 0, 2: 0xFFFF, 4: 0, 6: 0xFFFF, 0x46: 0, 0x48: 0xFFFF} for _ in range(3)]
        self.en_edges, self.car_edges = [], []
        self.fan_rpm = [3000, 3000]
        self.recovery = False                                                        # the module waits in recovery mode and draws nearly nothing
        self.loop = None                                                             # None: no stop button connected. True: closed

    def level(self, chip, bit, off):
        r = self.regs[chip]
        return off if r[6] >> bit & 1 else r[2] >> bit & 1

    @property
    def carrier(self):
        return self.bus > 9 and not self.level(0, 12, 1)

    @property
    def stop_mode_levels(self):
        return self.regs[0][2] & 0x7FFF, self.regs[2][2] & 0x1E

    def dip(self):
        """The supply fails for a moment: expanders in their start state, converters and bus off."""
        self.bus, self.en_low, self.car_ms = 0.0, 1000, 0
        self.regs = [{0: 0, 2: 0xFFFF, 4: 0, 6: 0xFFFF, 0x46: 0, 0x48: 0xFFFF} for _ in range(3)]

    def step(self, en):
        self.time += 1
        if en and self.en_low:
            self.en_edges.append((self.time, 1))
        if not en and not self.en_low:
            self.en_edges.append((self.time, 0))
        self.en_low = 0 if en else self.en_low + 1
        target = 23.47 if self.en_low < 1000 else 0.0
        self.bus += max(-0.2, min(1.4, target - self.bus))
        was = self.car_ms
        self.car_ms = self.car_ms + 1 if self.carrier else 0
        if bool(was) != bool(self.car_ms):
            self.car_edges.append((self.time, int(self.car_ms > 0)))

    def current(self, n):
        if n == 12:
            return 0 if not self.car_ms else 3500 if self.car_ms > 3100 and not self.recovery else 50
        if n < 12:
            bit = n if n < 10 else n
            return 400 if self.bus > 20 and self.level(0, bit, 0) else 0
        return {13: 2200, 14: 2200, 15: 9000}[n] if self.bus > 20 else 50

    def inputs(self, chip):
        if chip == 1:
            return 0x1FFF | (0x2000 if self.car_ms > 20 else 0) | (0x4000 if self.bus > 20 and not self.level(2, 4, 0) else 0)
        if chip == 2:
            return self.regs[2][2] & ~self.regs[2][6] & 0x1E | 1 | (0x60 if self.bus > 21 else 0)
        return self.regs[0][2]


class Board(emulate.Chip):
    def __init__(self, plant, flash, reset_flags=POWER, sram=None, image=None, start=emulate.FLASH, crystal=True):
        self.plant = plant
        self.flags, self.edge, self.edge_at = reset_flags, [False, False], [0, 0]
        self.enabled, self.exti, self.adc_done, self.tick_val = set(), 0, [False] * 3, 0
        self.i2c = None
        self.can_in, self.can_out, self.can_len = [], [], 0
        self.last_kick, self.kick_time, self.fault = 0, 0, None
        super().__init__(image or flash[start - emulate.FLASH:][:0x8000], flash=flash, noinit=sram, crystal=crystal, reset_flags=reset_flags, start=start)
        self.uc.mem_write(0x1FFF75A8, struct.pack('<HH', 1036, 1655))
        self.uc.mem_write(0x1FFF75CA, struct.pack('<H', 1378))
        for port in (GPIOA, GPIOB, GPIOC):
            self.write(port, 0xFFFFFFFF)                                              # all pins are analogue after a reset
        w, r = self.on_write, self.on_read
        w[VTOR] = lambda c, v: setattr(c, 'start', v)
        r[emulate.SYST_VAL] = Board._systick
        w[emulate.RCC_CSR] = Board._clear_flags
        r[emulate.RCC_CSR] = lambda c, v: c.flags
        for n, base in enumerate(ADC):
            r[base + 0x08] = lambda c, v: v & ~0x80000008                             # calibration and start end at once
            r[base] = lambda c, v, n=n: 1 | (0x60 if c.adc_done[n] else 0)
            w[base + 0x08] = lambda c, v, n=n: v & 8 and c._scan(n)
        w[I2C + 0x04], r[I2C + 0x18], w[I2C + 0x28], r[I2C + 0x24] = Board._i2c_cr2, Board._i2c_isr, Board._i2c_tx, Board._i2c_rx
        r[TIM2 + 0x24] = lambda c, v: c.plant.time * 1000 & 0xFFFFFFFF                # microseconds
        r[TIM2 + 0x10] = lambda c, v: sum(4 << n for n in (0, 1) if c.edge[n])        # the capture flags of channels 2 and 3
        r[TIM2 + 0x38], r[TIM2 + 0x3C] = (lambda c, v: c._capture(0)), (lambda c, v: c._capture(1))
        w[EXTI + 0x14], r[EXTI + 0x14] = (lambda c, v: setattr(c, 'exti', c.exti & ~v)), (lambda c, v: c.exti)
        r[RTC + 0x0C] = lambda c, v: v | 4
        r[GPIOB + 0x10] = lambda c, v: c.plant.pwr_en << 9 | 0xC080                   # PB9, SCL and SDA are high
        r[GPIOA + 0x10] = lambda c, v: 1 << 15
        r[GPIOC + 0x10] = lambda c, v: 1 << 13 | 1 << 14                              # FE_FLT and EXP_INT high, OVP low
        for i in range(4):
            w[NVIC_ISER + 4 * i] = lambda c, v, i=i: c.enabled.update(32 * i + b for b in range(32) if v >> b & 1)
            w[NVIC_ICER + 4 * i] = lambda c, v, i=i: c.enabled.difference_update(32 * i + b for b in range(32) if v >> b & 1)
        r[FDCAN + 0x44] = r[FDCAN + 0xC8] = lambda c, v: 0
        r[FDCAN + 0xC4] = lambda c, v: 3
        r[FDCAN + 0x90] = lambda c, v: min(1, len(c.can_in))
        w[FDCAN + 0xCC], w[FDCAN + 0x94] = Board._can_tx, Board._can_ack

    # ------------------------------------------------------------ registers
    def _clear_flags(self, v):
        self.flags = v & 0x00FFFFFF if v >> 23 & 1 else self.flags & 0xFF000000 | v & 0x00FFFFFF
    def _systick(self, _):
        load = self.read(emulate.SYST_LOAD) or 1
        self.tick_val = (self.tick_val - 170) % load                                  # every look at the clock takes a microsecond
        return self.tick_val

    def _scan(self, n):
        p, on = self.plant, self.plant.bus > 6
        mux = self.pins.get(('B', 12), 0) | self.pins.get(('B', 14), 0) << 1 | self.pins.get(('B', 15), 0) << 2
        r = 10e3 * math.exp(3435 * (1 / (p.temperature + 273.15) - 1 / 298.15))
        ntc = counts(3.3 * r / (r + 10e3)) if on else 0
        monitor = [counts(p.current(8 * m + mux) * MONITORS[8 * m + mux] * 1e-6 + 0.008) if on else 0 for m in (0, 1)]
        values = ({1: monitor[0], 3: counts(p.battery / 31), 4: counts(p.battery / 16), 16: 990, 18: 1505},
                  {2: monitor[1], 17: counts(p.bus / 11), 13: counts((12.0 if p.bus > 20 and not p.level(2, 4, 0) else 0) / 5.7), 3: ntc, 4: ntc, 12: 0},
                  {1: counts(4.8 / 5.5455) if p.loop and p.level(2, 3, 0) else 0, 12: ntc})[n]
        seq = self.read(ADC[n] + 0x4C)
        for i, pos in enumerate((9, 15, 21, 27)[:(seq & 3) + 1]):
            self.write(ADC[n] + 0x80 + 4 * i, values[seq >> pos & 31])
        self.adc_done[n] = True

    def _capture(self, n):
        self.edge[n] = False
        return self.edge_at[n]

    def _fans(self):
        """Two pulses for each turn, at least 2 ms apart here."""
        now = self.plant.time * 1000
        for n, rpm in enumerate(self.plant.fan_rpm):
            if rpm and self.plant.bus > 20 and now - self.edge_at[n] >= 30_000_000 // rpm:
                self.edge[n], self.edge_at[n] = True, now

    def _i2c_cr2(self, v):
        if not v >> 13 & 1:
            return
        chip, size, read = (v & 0x3FF) >> 1, v >> 16 & 255, v >> 10 & 1
        if not 0x20 <= chip <= 0x22:
            self.i2c = {'error': True}
            return
        if read:
            reg = self.i2c['data'][0]
            value = self.plant.inputs(chip - 0x20) if reg == 0 else self.plant.regs[chip - 0x20][reg * 2 if chip == 0x22 else reg]
            self.i2c = {'out': [value & 255, value >> 8][:size]}
        else:
            self.i2c = {'chip': chip - 0x20, 'left': size, 'data': [], 'end': v >> 25 & 1}

    def _i2c_isr(self, _):
        s = self.i2c
        if s is None:
            return 1
        if 'error' in s:
            return 1 << 4
        if 'out' in s:
            return 1 << 2 if s['out'] else 1 << 5
        return 1 << 1 if s['left'] else 1 << 5 if s['end'] else 1 << 6

    def _i2c_tx(self, v):
        s = self.i2c
        s['data'].append(v & 255)
        s['left'] -= 1
        if not s['left'] and len(s['data']) > 1:
            reg = s['data'][0]
            assert reg & 1 == 0 or s['chip'] == 2, 'register pair'
            self.plant.regs[s['chip']][reg * 2 if s['chip'] == 2 else reg] = s['data'][1] | (s['data'][2] << 8 if len(s['data']) > 2 else 0xFF00)

    def _i2c_rx(self, _):
        return self.i2c['out'].pop(0)

    def _can_tx(self, v):
        for n in range(3):
            if v >> n & 1:
                w = struct.unpack('<18I', self.uc.mem_read(CANRAM + 0x278 + 72 * n, 72))
                size = rk.FD_SIZES[w[1] >> 16 & 15]
                assert w[0] >> 30 == 1 and w[1] >> 20 & 3 == 3, 'extended identifier, FD, fast'
                self.can_out.append((w[0] & 0x1FFFFFFF, struct.pack('<16I', *w[2:])[:size]))

    def _can_ack(self, _):
        self.can_in.pop(0)
        self._can_load()

    def _can_load(self):
        if self.can_in:
            ident, data = self.can_in[0]
            self.uc.mem_write(CANRAM + 0xB0, struct.pack('<II', ident | 1 << 30, rk.FD_SIZES.index(len(data)) << 16 | 3 << 20) + data.ljust(64, b'\0'))

    # ------------------------------------------------------------ time
    @property
    def en_main(self):
        return bool(self.read(GPIOB) >> 12 & 3 == 1 and self.pins.get(('B', 6), 0))

    @property
    def sup_ok(self):
        return bool(self.read(GPIOB) >> 22 & 3 == 1 and self.pins.get(('B', 11), 0))

    @property
    def uart_pins(self):
        return self.read(GPIOA) >> 18 & 3 == 2

    def _steps(self, count):
        """Also goes on until interrupts are allowed again, because a waiting interrupt would come right then. The emulator stops behind
        a WFI instruction, not at it, so look there."""
        def go(n):
            return super(Board, self)._steps(n) or bytes(self.uc.mem_read((self.pc & ~1) - 2, 2)) == b'\x30\xbf'
        asleep = go(count)
        for _ in range(500):
            if asleep or not self.uc.reg_read(UC_ARM_REG_PRIMASK) & 1:
                break
            asleep = go(10)
        return asleep

    def handler(self, number):
        # The chip saves and clears the state of an IT block when an interrupt comes. The emulator does not, so leave the block first.
        while self.uc.reg_read(UC_ARM_REG_XPSR) & 0x0600FC00:
            self._steps(1)
        # As in the base class, but with a limit: a run without one would drop all translated code each time, that is ten times slower.
        saved, sp = self.uc.context_save(), self.uc.reg_read(UC_ARM_REG_SP)
        self.uc.reg_write(UC_ARM_REG_SP, (sp - 128) & ~7)
        self.uc.reg_write(UC_ARM_REG_LR, emulate.RETURN | 1)
        self.uc.emu_start(self.read(self.start + 4 * number) | 1, emulate.RETURN, count=100_000_000)
        self.uc.context_restore(saved)

    def run(self, ms):
        for _ in range(ms):
            super().run(1)
            masked = self.uc.reg_read(UC_ARM_REG_PRIMASK) & 1
            if self.can_in and IRQ_CAN in self.enabled and not masked:
                self.handler(16 + IRQ_CAN)
            if self.read(TIM6) & 1 and IRQ_TIM6 in self.enabled and not masked:
                self.handler(16 + IRQ_TIM6)
            if self.reset:                                                             # from inside of a handler
                raise emulate.Reset
            self.plant.step(self.en_main)
            self._fans()
            if self.kicks != self.last_kick:
                self.last_kick, self.kick_time = self.kicks, self.ms
            elif self.ms - self.kick_time > WATCHDOG_MS and not self.read(SCR) & 4:
                self.reset_flags = WATCHDOG
                raise emulate.Reset

    def send_can(self, frame):
        self.can_in += rk.can_split(frame, rk.Board.PWR, True)
        self._can_load()

    def count(self, run):
        """Instructions that the function run executes on the processor."""
        n = [0]

        def hook(*_):
            n[0] += 1
        h = self.uc.hook_add(UC_HOOK_CODE, hook)
        self.uc.ctl_flush_tb()                                                        # code from before the hook would not be counted
        run()
        self.uc.hook_del(h)
        self.uc.ctl_flush_tb()
        return n[0]


class Kit:
    """The board over several resets, and the module at the other end of the UART."""

    def __init__(self, flash, plant=None, **start):
        self.plant, self.flash, self.start = plant or Plant(), flash, start
        self.resets, self.seq, self.state, self.host = [], 0, {}, False
        self.chip = Board(self.plant, flash, **start)
        self.rx, self.join = rk.Receiver(), rk.CanJoiner(rk.Board.PWR, False)
        self.seen, self.host_state = [], dict(state=1, flags=5, module_type=1, fan_request=255, module_temperature=5000, module_power=600, vehicle_speed=0)

    def again(self, flags, cut=False):
        """The chip resets. cut: it had no supply, so the memory is lost."""
        self.resets.append((self.plant.time, flags))
        self.flash = self.chip.flash()
        self.chip = Board(self.plant, self.flash, reset_flags=flags, sram=None if cut else self.chip.sram(), start=emulate.FLASH if self.start.get('start') is None else self.start['start'])

    def run(self, ms):
        for i in range(ms):
            if self.host and self.plant.time % 1000 == 0:
                self.say(rk.HostState(**self.host_state))
            try:
                self.chip.run(1)
            except emulate.Reset:
                self.again(getattr(self.chip, 'reset_flags', SOFTWARE))
            for frame in self.rx.push(self.chip.take()):
                m = frame.message()
                self.state[type(m).__name__] = m
                self.seen.append(('uart', m))
            for ident, data in self.chip.can_out:
                frame = self.join.push(ident, data)
                if frame:
                    m = frame.message()
                    self.state[type(m).__name__] = m
                    self.seen.append(('can', m))
            self.chip.can_out.clear()

    def until(self, what, limit):
        for ms in range(limit):
            if what():
                return ms
            self.run(1)
        raise AssertionError(f'not within {limit} ms')

    def _frame(self, m):
        self.seq += 1
        return rk.Frame(ID[type(m).__name__], self.seq, 0, m.pack())

    def say(self, m):
        data = self._frame(m).wire()
        if self.chip.read(emulate.CH1) & 1:                                           # else the board has just started and does not listen yet
            self.chip.receive(data)

    def say_can(self, m):
        self.chip.send_can(self._frame(m))

    def command(self, m, can=False, limit=200):
        (self.say_can if can else self.say)(m)
        seq = self.seq                                                                 # HOST_STATE of run takes the next one
        self.state.pop('Ack', None)
        self.until(lambda: getattr(self.state.get('Ack'), 'acked_seq', None) == seq, limit)
        return self.state['Ack'].result
