# SPDX-License-Identifier: Apache-2.0
"""RK-NAV around the emulated microcontroller of common/tools/emulate.py: TIM2, SPI1 with the IMU, both UARTs with the simulated receiver,
ADC1, I2C1 with the TMP102 and the levels of the pins. The models follow the reading of the manual that the firmware also has, so they find
errors in the program and not in this reading. Within one ms the models are coarse: an interrupt can come up to 1 ms late."""
import ctypes
import struct
import sys
from pathlib import Path

HERE = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(HERE.parent / 'common' / 'tools'), str(HERE.parent / 'protocol' / 'python')]
import emulate                                                                       # noqa: E402
from unicorn import UC_HOOK_CODE                                                     # noqa: E402

TIM2, SPI1, USART2, USART3, I2C1 = 0x40000000, 0x40013000, 0x40004400, 0x40004800, 0x40005400
ADC1, DMA1, GPIOA, GPIOB = 0x50000000, 0x40020000, 0x48000000, 0x48000400
VTOR, SYST_VAL, SYST_LOAD, FL_ACR = 0xE000ED08, 0xE000E018, 0xE000E014, 0x40022000
TICKS = 170000                                                                       # per ms
IRQ_TIM2, IRQ_BURST = 28, 13


def dma(channel):
    return DMA1 + 0x08 + 0x14 * (channel - 1)


class Hang(Exception):
    """The program runs in a circle without a look at the clock."""


class Imu:
    """Registers of the IIM-42652 as far as src/imu.c uses them. Facts from the Linux driver inv_icm42600."""

    def __init__(self):
        self.reg, self.sample = bytearray(128), 0
        self.who = 0x6F

    def running(self):
        r = self.reg
        return r[0x4E] == 0x0F and r[0x65] == 8 and r[0x64] & 0x10 == 0

    def data(self):
        v = [2120, 0, 0, 4096, self.sample % 32000, -1000, 2000]
        return struct.pack('>7h', *v)

    def exchange(self, tx):
        address, read = tx[0] & 0x7F, tx[0] & 0x80
        if read and address == 0x1D:
            return bytes(1) + self.data()[:len(tx) - 1]
        if read:
            return bytes([0, self.who if address == 0x75 else self.reg[address]])
        self.reg[address] = tx[1]
        if address == 0x11 and tx[1] & 1:
            self.reg = bytearray(128)
            self.reg[0x64] = self.reg[0x2D] = 0x10
        return bytes(2)


class Board(emulate.Chip):
    def __init__(self, image, flash=None, noinit=None, receiver=None, receiver_start_ms=1000, ppm=20.0, start=emulate.FLASH, **kw):
        super().__init__(image, flash, noinit, start=start, **kw)
        self.rcv, self.ppm = receiver, ppm
        self.sub, self.base, self.in_handler = 0, 0, False
        self.cost, self.instructions = {}, 0
        self.hang_us = 0                                                             # us of real time without a sleep, 0: no limit. The limit costs much time
        self.sr, self.wrote = 0, {}
        self.imu, self.next_imu, self.spi, self.ncs = Imu(), None, None, 1
        self.rx_fifo, self.dma_flags = [], 0
        self.uart_size = [0, 0]
        self.pps_level, self.pps_fall, self.level = 0, None, [0, 0]
        self.edges = [[], []]                                                        # (tick, level) of FSYNC and PPS_SYN
        self.pps = []                                                                # ticks of the PPS of the receiver
        self.rail_at, self.adc_isr = None, 0
        self.i2c, self.i2c_isr = None, 1
        self.calls, self.receiver_powered = {}, False
        self.receiver_start_ms = receiver_start_ms
        for addr, value in ((0x1FFF75AA, 1655), (0x1FFF75A8, 1037), (0x1FFF75CA, 1385)):   # calibration of an invented chip
            self.uc.mem_write(addr, struct.pack('<H', value))
        r, w = self.on_read, self.on_write
        r[SYST_VAL] = lambda c, v: self.read(SYST_LOAD) - self._tick()
        r[TIM2 + 0x24] = lambda c, v: (self.base + self._tick()) & 0xFFFFFFFF
        r[TIM2 + 0x10] = lambda c, v: self.sr
        w[TIM2 + 0x10] = self._w_tim_sr
        r[TIM2 + 0x34] = lambda c, v: self._captured(0x02, v)
        r[TIM2 + 0x38] = lambda c, v: self._captured(0x04, v)
        w[TIM2 + 0x3C] = lambda c, v: self._w_compare(0, v)
        w[TIM2 + 0x40] = lambda c, v: self._w_compare(1, v)
        w[TIM2 + 0x1C] = self._w_modes
        w[GPIOA + 0x18] = lambda c, v: self._w_pins('A', v)
        r[GPIOA + 0x10] = lambda c, v: self.pps_level | self.level[1] << 3
        r[GPIOB + 0x10] = lambda c, v: 2 if self.rail() else 0
        w[SPI1 + 0x0C] = self._w_spi
        r[SPI1 + 0x0C] = lambda c, v: self.rx_fifo.pop(0) if self.rx_fifo else 0
        r[SPI1 + 0x08] = lambda c, v: 2 | (1 if self.rx_fifo else 0)
        w[SPI1 + 0x04] = self._w_spi_cr2
        r[DMA1] = lambda c, v: self.dma_flags
        w[dma(5)] = lambda c, v: self._uart_rx_on(0, 5, v)
        w[dma(7)] = lambda c, v: self._uart_rx_on(1, 7, v)
        w[dma(6)] = lambda c, v: self._uart_tx(0, 6, 16, v)
        w[dma(8)] = lambda c, v: self._uart_tx(1, 8, 96, v)
        w[ADC1 + 0x08] = self._w_adc
        r[ADC1 + 0x08] = lambda c, v: v & ~0x80000004
        r[ADC1] = lambda c, v: self.adc_isr
        r[ADC1 + 0x40] = lambda c, v: {15: 1880, 18: 1504, 16: 1100}[self.read(ADC1 + 0x30) >> 6 & 31]
        w[I2C1 + 0x04] = self._w_i2c
        w[I2C1 + 0x28] = lambda c, v: setattr(self, 'i2c_isr', 0x40)                 # TC
        r[I2C1 + 0x18] = lambda c, v: self.i2c_isr
        r[I2C1 + 0x24] = self._r_i2c
        w[VTOR] = lambda c, v: setattr(self, 'start', v)

    # -- time
    def _tick(self):
        """Every look at a clock takes a little, so waiting loops end."""
        self.sub = min(self.sub + 60, TICKS - 1)
        if self.sub == TICKS - 1 and not self.in_handler:
            self.uc.emu_stop()
        return self.sub

    def true(self, tick):
        return tick / 0.17 / (1 + self.ppm * 1e-6)

    def tick_of(self, t):
        return t * 0.17 * (1 + self.ppm * 1e-6)

    def rail(self):
        return self.rail_at is not None and self.ms - self.rail_at > 60

    # -- TIM2
    def _captured(self, flag, value):
        self.sr &= ~flag
        return value

    def _w_tim_sr(self, chip, value):
        self.sr &= value

    def _w_compare(self, channel, value):
        ahead = (value - (self.base + self.sub)) & 0xFFFFFFFF
        assert ahead < 1 << 31, f'compare channel {channel} set {(1 << 32) - ahead} ticks too late'
        self.wrote[channel] = self.base + self.sub + ahead

    def _set_level(self, channel, tick, level):
        if level != self.level[channel]:
            self.level[channel] = level
            self.edges[channel].append((tick, level))
            if level and self.rcv:
                self.rcv.lib_event(channel + 1, ctypes.c_double(self.true(tick)))

    def _w_modes(self, chip, value):
        """The forced modes act at once. In the others the tick in the register makes an edge, also with the interrupt off."""
        for channel in (0, 1):
            mode = value >> (4 + 8 * channel) & 7
            if mode in (4, 5):
                self._set_level(channel, self.base + self.sub, mode & 1)

    def _capture(self, number, tick):
        if self.sr & 2 << number:
            self.sr |= 0x200 << number                                               # overcapture
        self.write(TIM2 + 0x34 + 4 * number, int(tick) + 1 & 0xFFFFFFFF)
        self.sr |= 2 << number

    def _timer(self):
        """All edges of this ms. The counter goes on to the last of them."""
        end, last = self.base + TICKS, 0
        for channel in (0, 1):
            tick = self.wrote.get(channel)
            if tick is not None and tick < end:
                del self.wrote[channel]
                mode = self.read(TIM2 + 0x1C) >> (4 + 8 * channel) & 7
                self._set_level(channel, tick, {1: 1, 2: 0, 4: 0}.get(mode, self.level[channel]))
                self.sr |= 8 << channel
                last = max(last, tick - self.base)
        if self.imu.running() and self.rail():
            if self.next_imu is None:
                self.next_imu = self.base + 30 * TICKS
            if self.next_imu < end:
                self.imu.sample += 1
                self._capture(1, self.next_imu)
                last = max(last, self.next_imu - self.base)
                self.next_imu += 5.02 * TICKS
        else:
            self.next_imu = None
        if self.rcv and self.receiver_powered:
            edge = self.rcv.lib_ms(ctypes.c_double(self.true(self.base)), ctypes.c_double(self.true(end)))
            if edge >= 0:
                tick = self.tick_of(edge)
                self.pps.append(tick)
                self.pps_level, self.pps_fall = 1, self.ms + 100
                self._capture(0, tick)
                last = max(last, tick - self.base)
            for port, channel in ((0, 5), (1, 7)):
                baud = self._baud(port)
                buf = ctypes.create_string_buffer(256)
                n = self.rcv.lib_read(port, baud, buf, 256) if baud else 0
                if n and self.uart_size[port]:
                    self._ring(port, channel, buf.raw[:n])
        if self.pps_fall is not None and self.ms >= self.pps_fall:
            self.pps_level, self.pps_fall = 0, None
        self.sub = int(min(max(last + 200, 0), TICKS - 1))
        if self.sr & self.read(TIM2 + 0x0C) & 0x1E:
            self.pending.add(IRQ_TIM2)

    # -- pins
    def _w_pins(self, port, value):
        for bit in range(16):
            if value >> bit & 1:
                self.pins[port, bit] = 1
            elif value >> bit + 16 & 1:
                self.pins[port, bit] = 0
        ncs = self.pins.get(('A', 4), 1)
        if ncs != self.ncs:
            self.ncs, self.spi = ncs, b''

    # -- SPI1
    def _w_spi(self, chip, value):
        assert self.ncs == 0 and self.rail(), 'SPI without chip select or supply'
        self.spi += bytes([value & 0xFF])
        self.rx_fifo.append(self.imu.exchange(self.spi)[1] if len(self.spi) == 2 else 0)

    def _w_spi_cr2(self, chip, value):
        if value & 3 == 3:                                                           # both DMA requests: the burst
            assert self.ncs == 0 and self.rail(), 'burst without chip select or supply'
            tx = bytes(self.uc.mem_read(self.read(dma(4) + 12), self.read(dma(4) + 4)))
            assert len(tx) == 15 and self.read(dma(3)) & 1 and self.read(dma(4)) & 1
            self.uc.mem_write(self.read(dma(3) + 12), self.imu.exchange(tx))
            self.pending.add(IRQ_BURST)

    # -- UARTs of the receiver
    def _baud(self, port):
        brr = self.read((USART3, USART2)[port] + 0x0C)
        real = 170e6 / brr if brr else 0
        for nominal in (115200, 921600):                                             # a UART takes a rate that is 2 % off
            if abs(real - nominal) < 0.02 * nominal:
                return nominal
        return round(real)

    def _uart_rx_on(self, port, channel, value):
        if value & 1:
            self.uart_size[port] = self.read(dma(channel) + 4)

    def _ring(self, port, channel, data):
        size, left, at = self.uart_size[port], self.read(dma(channel) + 4), self.read(dma(channel) + 12)
        for b in data:
            self.uc.mem_write(at + size - left, bytes([b]))
            left = left - 1 or size
        self.write(dma(channel) + 4, left)

    def _uart_tx(self, port, channel, irq, value):
        if value & 1:
            data = bytes(self.uc.mem_read(self.read(dma(channel) + 12), self.read(dma(channel) + 4)))
            assert self.rail(), 'the receiver is driven without its supply'
            if self.rcv:
                self.rcv.lib_byte(port, self._baud(port), data, len(data), ctypes.c_double(self.true(self.base + self.sub)))
            self.pending.add(irq)

    # -- ADC1 and I2C1
    def _w_adc(self, chip, value):
        self.adc_isr = (1 if value & 1 else 0) | (4 if value & 4 else 0)

    def _w_i2c(self, chip, value):
        if value & 1 << 13:                                                          # START
            assert value >> 1 & 0x7F == 0x48
            if value & 1 << 10:
                self.i2c, self.i2c_isr = [0x19, 0x00], 0x04                          # RXNE, 25.00 C
            else:
                self.i2c_isr = 0x02                                                  # TXIS

    def _r_i2c(self, chip, value):
        v = self.i2c.pop(0)
        if not self.i2c:
            self.i2c_isr = 0x20                                                      # STOPF
        return v

    # -- running
    def handler(self, number):
        self.calls[number] = self.calls.get(number, 0) + 1
        self.in_handler = True
        before = self.instructions
        super().handler(number)
        self.in_handler = False
        self.cost.setdefault(number, []).append(self.instructions - before)

    def count(self, on):
        """Counts every instruction from now on, which is slow. self.cost has a list per interrupt."""
        self.cost, self.instructions = {}, 0
        if on:
            def one(uc, address, size, _):
                self.instructions += 1
            self.hook = self.uc.hook_add(UC_HOOK_CODE, one)
        else:
            self.uc.hook_del(self.hook)
        self.uc.ctl_remove_cache(emulate.FLASH, emulate.FLASH + emulate.FLASH_SIZE)  # code that was translated before does not know the hook

    def _go(self):
        """Runs until the program sleeps or has used up its ms. Much faster than counting instructions as emulate.py does."""
        try:
            self.uc.emu_start(self.pc, 0, timeout=self.hang_us)
        except emulate.UcError as e:
            raise RuntimeError(f'{e} at pc {self.uc.reg_read(emulate.UC_ARM_REG_PC):#x}, unmapped access {self.unmapped}') from e
        self.pc = self.uc.reg_read(emulate.UC_ARM_REG_PC) | 1
        if self.reset:
            raise emulate.Reset
        if self.uc.mem_read((self.pc & ~1) - 2, 2) != b'\x30\xbf' and self.sub < TICKS - 1:
            raise Hang(f'the program does not sleep, pc {self.pc:#x}')

    def _ms(self):
        for _ in range(50):
            if self.uc.reg_read(emulate.UC_ARM_REG_PRIMASK) & 1 == 0:
                for number in sorted(self.pending):
                    self.pending.discard(number)
                    self.handler(16 + number)
                    if self.reset:
                        raise emulate.Reset
            self._go()
            if not self.pending or self.sub >= TICKS - 1:
                break
        if self.read(0xE000E010) & 3 == 3 and self.uc.reg_read(emulate.UC_ARM_REG_PRIMASK) & 1 == 0:
            self.handler(emulate.SYSTICK)
        self.ms += 1

    def run(self, ms):
        for _ in range(ms):
            if self.pins.get(('B', 12)) == 1:
                self.rail_at = self.ms if self.rail_at is None else self.rail_at
            elif self.pins.get(('B', 12)) == 0:
                self.rail_at = None
            if self.rcv and self.rail() and not self.receiver_powered:
                self.receiver_powered = True
                self.rcv.lib_power(ctypes.c_double(self.true(self.base)), ctypes.c_double(self.receiver_start_ms * 1e6))
            self.sub = 0
            if self.read(TIM2) & 1:
                self._timer()
                self._ms()
                self.base += TICKS
            else:
                self._ms()


def load_receiver(path):
    lib = ctypes.CDLL(str(path))
    lib.lib_ms.restype = ctypes.c_double
    lib.lib_read.restype = ctypes.c_size_t
    lib.lib_byte.argtypes = [ctypes.c_uint, ctypes.c_uint, ctypes.c_char_p, ctypes.c_size_t, ctypes.c_double]
    lib.lib_read.argtypes = [ctypes.c_uint, ctypes.c_uint, ctypes.c_char_p, ctypes.c_size_t]
    lib.lib_corrections.restype = ctypes.c_size_t
    return lib
