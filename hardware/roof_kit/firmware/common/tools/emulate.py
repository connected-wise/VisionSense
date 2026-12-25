# SPDX-License-Identifier: Apache-2.0
"""Runs a target image on an emulated Cortex-M4 with a small model of the STM32G474: clock, SysTick, flash, reset flags, USART1 with DMA.
Needs the Python package unicorn. The model only knows what the shared code uses. Every other register is plain memory, so this finds errors
in the start code, the linker script and the program flow. It says nothing about timing, electrical behaviour or the real peripherals.
A board test can add models with `on_write` and `on_read`: {address: function(chip, value)}, the read function returns the value."""
import struct

from unicorn import UC_ARCH_ARM, UC_HOOK_MEM_READ, UC_HOOK_MEM_UNMAPPED, UC_HOOK_MEM_WRITE, UC_MODE_MCLASS, UC_MODE_THUMB, Uc, UcError
from unicorn.arm_const import (UC_ARM_REG_LR, UC_ARM_REG_MSP, UC_ARM_REG_PC, UC_ARM_REG_PRIMASK, UC_ARM_REG_SP, UC_CPU_ARM_CORTEX_M4)

FLASH, FLASH_SIZE, PAGE = 0x08000000, 512 * 1024, 2048
RCC, FLASH_R, DMA1, USART1, IWDG = 0x40021000, 0x40022000, 0x40020000, 0x40013800, 0x40003000
SCB_AIRCR, ICSR, SYST_VAL, SYST_LOAD = 0xE000ED0C, 0xE000ED04, 0xE000E018, 0xE000E014
RCC_CR, RCC_CFGR, RCC_CSR = RCC, RCC + 0x08, RCC + 0x94
FL_KEYR, FL_SR, FL_CR, FL_OPTR = FLASH_R + 0x08, FLASH_R + 0x10, FLASH_R + 0x14, FLASH_R + 0x20
CH1, CH2 = DMA1 + 0x08, DMA1 + 0x1C                                                  # CCR, CNDTR, CPAR, CMAR
IRQ_DMA1_CH2, IRQ_USART1, SYSTICK = 12, 37, 15
RETURN = 0x1FFF0000                                                                  # a handler returns here, empty memory of the model
STEPS_PER_MS = 20000                                                                 # instructions between two ticks. The chip can do up to 170000


class Reset(Exception):
    """The program has reset the chip."""


class Chip:
    def __init__(self, image, flash=None, noinit=None, crystal=True, reset_flags=0x08000000, start=FLASH):
        self.uc = uc = Uc(UC_ARCH_ARM, UC_MODE_THUMB | UC_MODE_MCLASS)
        uc.ctl_set_cpu_model(UC_CPU_ARM_CORTEX_M4)
        for base, size in ((FLASH, FLASH_SIZE), (0x20000000, 0x18000), (0x10000000, 0x8000), (0x1FFF0000, 0x10000),
                           (0x40000000, 0x40000), (0x48000000, 0x10000), (0x50000000, 0x10000), (0xE0000000, 0x100000)):
            uc.mem_map(base, size)
        uc.mem_write(FLASH, flash or b'\xff' * FLASH_SIZE)
        uc.mem_write(start, image)
        uc.mem_write(0x20000000, noinit or bytes(i * 73 & 255 for i in range(0x18000)))   # memory holds rubbish after power on
        uc.mem_write(0x1FFF7590, bytes(range(1, 13)))                                # unique number
        self.start, self.crystal = start, crystal
        self.ms, self.kicks, self.sent, self.erases, self.keys, self.reset = 0, 0, bytearray(), [], [], False
        self.pins, self.unmapped, self.rx_size = {}, None, 0
        self.on_write, self.on_read = {}, {}
        self.write(RCC_CSR, reset_flags)
        self.write(FL_CR, 0x80000000)
        self.write(FL_OPTR, 1 << 22)
        self.write(RCC_CR, 0x500)
        self.write(USART1 + 0x1C, 0xC0)
        uc.hook_add(UC_HOOK_MEM_READ, self._read, begin=0x40000000, end=0xE00FFFFF)
        uc.hook_add(UC_HOOK_MEM_WRITE, self._write, begin=0x40000000, end=0xE00FFFFF)
        uc.hook_add(UC_HOOK_MEM_WRITE, self._write_flash, begin=FLASH, end=FLASH + FLASH_SIZE - 1)
        uc.hook_add(UC_HOOK_MEM_UNMAPPED, self._bad)
        sp, entry = struct.unpack('<II', image[:8])
        uc.reg_write(UC_ARM_REG_MSP, sp)
        uc.reg_write(UC_ARM_REG_SP, sp)
        self.pc = entry | 1
        self.pending = set()

    def read(self, addr):
        return struct.unpack('<I', self.uc.mem_read(addr, 4))[0]

    def write(self, addr, value):
        self.uc.mem_write(addr, struct.pack('<I', value & 0xFFFFFFFF))

    def _bad(self, uc, access, addr, size, value, _):
        self.unmapped = (access, addr, uc.reg_read(UC_ARM_REG_PC))
        return False

    def _read(self, uc, access, addr, size, value, _):
        v = self.read(addr & ~3)
        if addr in self.on_read:
            v = self.on_read[addr](self, v)
        elif addr == RCC_CR:                                                         # the ready bits follow the enable bits
            v &= ~0x02020000
            v |= (0x20000 if v & 0x10000 and self.crystal else 0) | (0x02000000 if v & 0x01000000 else 0)
        elif addr == RCC_CFGR:
            v = v & ~0xC | (v & 3) << 2
        elif addr in (FL_SR, IWDG + 0x0C, ICSR):
            v = 0
        elif addr == SYST_VAL:
            v = self.read(SYST_LOAD) // 2
        else:
            return
        self.write(addr, v)

    def _write(self, uc, access, addr, size, value, _):
        value &= 0xFFFFFFFF
        if addr in self.on_write:
            self.on_write[addr](self, value)
        elif addr == SCB_AIRCR and value & 4:
            self.reset = True
            uc.emu_stop()
        elif addr == IWDG and value == 0xAAAA:
            self.kicks += 1
        elif addr == FL_KEYR:
            self.keys = (self.keys + [value])[-2:]
            if self.keys == [0x45670123, 0xCDEF89AB]:
                self.write(FL_CR, 0)
        elif addr == FL_CR and value & 0x10000 and value & 2:                        # STRT with PER
            page = (value >> 3 & 0x7F) + (128 if value & 0x800 else 0)
            self.erases.append(page)
            uc.mem_write(FLASH + page * PAGE, b'\xff' * PAGE)
        elif addr == CH1 and value & 1:
            self.rx_size = self.read(CH1 + 4)
        elif addr == CH2 and value & 1:
            n, at = self.read(CH2 + 4), self.read(CH2 + 12)
            self.sent += uc.mem_read(at, n)
            self.pending.add(IRQ_DMA1_CH2)
        elif 0x48000000 <= addr < 0x48002000 and addr & 0x3FF == 0x18:               # BSRR of a port
            port = 'ABCDEFG'[(addr >> 10) & 15]
            for bit in range(16):
                if value >> bit & 1:
                    self.pins[port, bit] = 1
                elif value >> bit + 16 & 1:
                    self.pins[port, bit] = 0

    def _write_flash(self, uc, access, addr, size, value, _):
        if self.read(FL_CR) & 0x80000001 != 1 or size != 4:
            raise RuntimeError(f'write to locked flash at {addr:#x}')
        if self.read(addr) != 0xFFFFFFFF:
            raise RuntimeError(f'write over used flash at {addr:#x}')

    def receive(self, data):
        """Bytes from the module, as the DMA would store them."""
        size, left, at = self.rx_size, self.read(CH1 + 4), self.read(CH1 + 12)
        for b in data:
            self.uc.mem_write(at + size - left, bytes([b]))
            left = left - 1 or size
        self.write(CH1 + 4, left)
        if self.read(USART1) & 0x10:                                                 # IDLEIE
            self.pending.add(IRQ_USART1)

    def handler(self, number):
        """Runs an interrupt handler to its end and goes back, with all registers as before."""
        saved = self.uc.context_save()
        sp = self.uc.reg_read(UC_ARM_REG_SP)
        self.uc.reg_write(UC_ARM_REG_SP, (sp - 128) & ~7)
        self.uc.reg_write(UC_ARM_REG_LR, RETURN | 1)
        self.uc.emu_start(self.read(self.start + 4 * number) | 1, RETURN)
        self.uc.context_restore(saved)

    def _steps(self, count):
        try:
            self.uc.emu_start(self.pc, 0, count=count)
        except UcError as e:
            raise RuntimeError(f'{e} at pc {self.uc.reg_read(UC_ARM_REG_PC):#x}, unmapped access {self.unmapped}') from e
        self.pc = self.uc.reg_read(UC_ARM_REG_PC) | 1
        if self.reset:
            raise Reset
        if self.uc.mem_read(self.pc & ~1, 2) == b'\x30\xbf':                          # WFI: sleep until the next interrupt
            self.pc += 2
            return True
        return False

    def run(self, ms):
        """Runs for a number of ticks. Raises Reset when the program resets the chip."""
        for _ in range(ms):
            left = STEPS_PER_MS
            while left > 0:
                asleep = self._steps(1000)
                left -= 1000
                if self.uc.reg_read(UC_ARM_REG_PRIMASK) & 1 == 0 and self.pending:
                    for number in sorted(self.pending):
                        self.pending.discard(number)
                        self.handler(16 + number)
                elif asleep:
                    break
            if self.read(0xE000E010) & 3 == 3 and self.uc.reg_read(UC_ARM_REG_PRIMASK) & 1 == 0:
                self.handler(SYSTICK)
            self.ms += 1

    def flash(self):
        return bytes(self.uc.mem_read(FLASH, FLASH_SIZE))

    def sram(self):
        return bytes(self.uc.mem_read(0x20000000, 0x18000))

    def take(self):
        data, self.sent = bytes(self.sent), bytearray()
        return data
