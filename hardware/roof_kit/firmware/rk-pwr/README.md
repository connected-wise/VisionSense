# Firmware of the power board RK-PWR

Supervisor on the STM32G474CET6. It starts and stops the 23.5 V bus, the computer module and the sensor outputs, watches voltages, currents and temperatures, drives the fans and gives the signal "motion permitted". It implements section 12 of [DESIGN.md](../../electronics/rk-pwr/DESIGN.md).

**State: nothing here has run on a real board.** No board exists. The logic is tested on a computer against a simulated kit, the images in a processor emulator. See "What was not tried".

| Folder | Content |
|---|---|
| `src/` | The program. `pwr` power sequence and carrier rules, `limits` heat and power limit, `fans`, `meas` scaling and calibration, `expand` I2C expanders, `keep` memory that survives a reset, `ctl` control tick of 1 kHz, `app` messages, settings and event log |
| `src/hw.h` | The only door to the hardware. The files above use no register |
| `src/g4/` | The same door on the chip: converters, timers, I2C, pins, Stop mode, CAN FD |
| `src/boot/` | Flash slots, update, SHA-256, Ed25519, recovery mode |
| `loader/` | Boot loader |
| `bringup/` | Text console for the first power up, section 11 of DESIGN.md |
| `tools/image.py` | Signs a program, packs the file for the first programming, makes keys |
| `tests/` | Simulated kit, host tests, emulator tests |

## Build and test

```
make                     # host tests, all images, emulator
make test                # host tests with address and undefined behaviour checks, about 90 s
make images              # program, boot loader, bring-up program, factory file
make emulate             # runs the images in the emulator, about 4 minutes. Needs the Python package unicorn
make coverage            # the host tests with gcov
make check               # cppcheck
make BUILD=/some/folder  # output somewhere else
```

Needed besides the list in [../README.md](../README.md): the Python package `cryptography` for signing.

| Test | What it does |
|---|---|
| `test_units.c` | Memory record, measurement, expanders, fans, limits, hash and signature with the published test values |
| `test_power.c` | Every row of the tables 12.4 and 12.5. Faults: brown-out, load dump cut, short on each output, stuck power-good, blocked I2C, lost heartbeat, thermistor open or short, dead converter, reset in every state and at many moments, clock wrap. Rules that must always hold are checked in every millisecond |
| `test_update.c` | Update, refused files, power cut at 325 points of the installation and of the way back, recovery |
| `test_images.py` | The real images in the emulator: start through the boot loader, resets while the kit runs, stop loop, update, a program that hangs, recovery over CAN, Stop mode, dead crystal, bring-up console |

## Safety rules

- The outputs change only in the control tick. One place, `pwr.c`, decides about them.
- A reset at any moment does not cut the computer module. The expanders keep the outputs, and EN_MAIN goes high again before the start code clears the memory of the program. The board holds EN_MAIN for about 1 s, the emulator counts about 5200 instructions, less than 1 ms.
- After more than 3 such restarts in a row EN_MAIN stays low and the kit starts from the beginning. The count goes back to zero when the program has run for a while.
- The watchdog of 500 ms is served only from the control tick, and only while the main loop has checked in within 2 s.
- "Motion permitted" is on only with a closed or never connected stop loop, no fault at all, a module that reports ready and asks for it, and a heartbeat within 3.5 s. It is off during every restart and update.
- If the converters give no values or the expanders do not answer for 10 s, the kit shuts down in order.

## Flash

| Address | Size | Content |
|---|---|---|
| 0x08000000 | 32 KB | Boot loader |
| 0x08008000 | 112 KB | Program that runs |
| 0x08024000 | | Not used |
| 0x08040000 | 112 KB | New program from the update |
| 0x0805C000 | 112 KB | Previous program |
| 0x08078000 | 2 x 2 KB | Parameters |
| 0x08079000 | 16 KB | Event log |
| 0x0807D000 | 2 x 2 KB | Boot record |

An image can have 110 KB. The rest of a slot holds its trailer with length, hash and signature. The download slot of the other board is larger, so its tool accepts files that are too long for this one. This board refuses them.

## First programming

1. Build with an own key: `python3 tools/image.py new-key KEY.pem`, then `make images PUBKEY=... RELEASE=1`, then sign and pack with `tools/image.py`. Keep the key file away from the source files.
2. For the first power up of a board write `rk-pwr-bringup.bin` to 0x08000000 over J12 (SWD) and follow section 11 of DESIGN.md. Do not connect RK-NET. The console is on J12 with 115200 baud. `help` lists the commands with the step they belong to.
3. Check in the option bytes that DBANK is set.
4. Write `rk-pwr-factory.bin` to 0x08000000.
5. Protect the boot loader: write protection of bank 1, pages 0 to 15. The firmware does not do this itself.
6. Write the calibration gains (parameters of the current monitors) after the end of line test. The zero of each monitor is measured while its output is off.

`make images` without `RELEASE=1` uses the development key. **Everybody with these files knows that key.** A board with it accepts a program from anybody. `RELEASE=1` refuses it.

## Update

The module sends FW_BEGIN with hash and signature, FW_DATA, FW_END, then RESET. The kit stays on.

1. The program checks hash and signature, then restarts into the boot loader.
2. The boot loader checks again, copies the running program to the slot "previous" and the new one to its place. A power cut at any point leaves one whole program.
3. The new program is on trial. It confirms itself when for 30 s the module has talked to it and the converters and expanders have worked.
4. Without that it starts again after 120 s. After three starts the boot loader goes back to the previous program. The same happens when it hangs, with the watchdog.

Without any good program the boot loader waits for one on the UART and on the service CAN bus. After 600 s it switches all off and sleeps until CAN or PWR_EN wakes it. PROTOCOL.md excludes updates over CAN for the running program. Only the boot loader accepts them there, because the UART needs a running module.

## Measured on the build

| Item | Value |
|---|---|
| Program | 42 KB flash of 110 KB, 16 KB RAM and 8 KB stack of 96 KB |
| Boot loader | 26 KB flash of 32 KB |
| Bring-up program | 21 KB flash |
| Stack | 2.6 KB used in the emulator with a signature check. The compiler reports give 2.8 KB for the deepest direct path. Interrupts add less than 1 KB |
| Control tick | 4000 instructions, about 50 us. The I2C bus adds 115 us on average and 245 us at most, because the tick waits for it. Load about 16 %, at most 30 % |
| Signature check | 5.6 million instructions between two services of the watchdog, about 70 ms at 170 MHz |

Times are counted instructions with 2 clock cycles each, not measurements.

## Good to know

- The first CAN frame that wakes a sleeping board is lost. Send the request twice.
- A kit without ignition wire that was switched off by the module starts again with PWR_EN, with a new connection of the battery or from the service bus.
- After the battery is connected the module gets its supply after 10 s. The board cannot know how long it was off.
- There is no sensor for the outside temperature. The power limit uses the chip temperature minus 8 K as the air at the board. That is an estimate.
- Numbers marked "proposed" in `pwr.h`, `limits.h` and `fans.h` have no source in a document.

## What was not tried

| Item | State |
|---|---|
| Everything on a chip | Clocks, converters, timers, I2C, CAN FD, Stop mode and flash routines were compiled and run in the emulator. Its models were written from the same knowledge as the drivers, so they cannot find a wrong idea about a register |
| Facts from memory | Marked "(memory)" in the source: addresses of the factory calibration, converter channels of the reference and the temperature sensor, wake-up line of the RTC, clock choice of I2C1 and FDCAN, message memory of the FDCAN, 25 kHz and 2 pulses for the fans. Compare them with RM0440, the datasheet and the fan before the first start |
| Real power parts | The simulated converters, switches and loads use the numbers of DESIGN.md. Inrush, noise on the monitors and the time of the load dump cut are not known |
| Load of the interrupts | Counted, not measured. The board reports its own value in HEARTBEAT |
| CAN FD on a real bus | The bit rates of 500 kbit/s and 2 Mbit/s are a proposal |
| Life of the flash | The settings of the kit are kept in memory that survives a reset, not in flash. The event log writes only on events |
