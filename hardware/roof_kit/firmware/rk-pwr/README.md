# Firmware of the power board RK-PWR

Supervisor on the STM32G474CET6. It starts and stops the 23.5 V bus, the computer module and the sensor outputs, watches voltages, currents and temperatures, drives the fans and gives the signal "motion permitted". It implements section 12 of [DESIGN.md](../../electronics/rk-pwr/DESIGN.md).

**State: nothing here has run on a real board.** No board exists. The logic is tested on a computer against a simulated kit, the images in a processor emulator. See "What was not tried".

| Folder | Content |
|---|---|
| `src/` | The program. `pwr` power sequence and carrier rules, `limits` heat and power limit, `fans`, `meas` scaling and calibration, `expand` I2C expanders, `keep` memory that survives a reset, `handover` first steps after a reset, for the program and the boot loader, `ctl` control tick of 1 kHz, `app` messages, settings and event log |
| `src/hw.h` | The only door to the hardware. The files above use no register |
| `src/g4/` | The same door on the chip: converters, timers, I2C, pins, Stop mode, CAN FD |
| `src/boot/` | Flash slots, update, SHA-256, Ed25519, recovery mode |
| `loader/` | Boot loader |
| `bringup/` | Text console for the first power up, section 11 of DESIGN.md |
| `tools/image.py` | Signs a program, packs the file for the first programming, makes keys |
| `tools/service.py` | Service hold from a computer, over the service bus or over J12 |
| `tests/` | Simulated kit, host tests, emulator tests |

## Build and test

```
make                     # host tests, all images, emulator
make test                # host tests with address and undefined behaviour checks, about 2 minutes
make images              # program, boot loader, bring-up program. The factory file only with the development key
make release             # builds this board and RK-NAV with an own key and looks for the development key in the files
make emulate             # runs the images in the emulator, about 6 minutes. Needs the Python package unicorn
make coverage            # the host tests with gcov
make check               # cppcheck
make BUILD=/some/folder  # output somewhere else
```

Needed besides the list in [../README.md](../README.md): the Python package `cryptography` for signing.

| Test | What it does |
|---|---|
| `test_units.c` | Memory record, measurement, expanders, fans, limits, hash and signature with the published test values |
| `test_power.c` | Every row of the tables 12.4 and 12.5. Faults: brown-out, short dip of the supply with and without the content of the memory, load dump cut, short on each output, stuck power-good, blocked I2C, lost heartbeat, thermistor open or short, dead converter, single missing converter results, reset in every state and at many moments, clock wrap, a host that repeats SHUTDOWN, commands from the service bus, two starts without a sleep in between, 1 to 3 restarts while the carrier is off. The service hold: who may ask, time limit, all protections, a reset at many moments. Rules that must always hold are checked in every millisecond, for example 10 ms between the camera boards and the carrier and no start into a bus that is still charged |
| `test_update.c` | Update, refused files, power cut at 325 points of the installation and of the way back, at every word of the first page and at 150 points of an older program that was allowed, a program without a trailer, older programs, a program on trial while the service bus wakes the board 12 times, recovery |
| `test_service.py` | The two links of `tools/service.py`, with a pseudo terminal and a pair of sockets |
| `test_release.py` | The steps for boards that leave the desk, for both boards: development key refused, no old factory file left, files with different keys refused |
| `test_images.py` | The real images in the emulator: start through the boot loader, resets while the kit runs, short dip of the supply, stop loop, update, a program that hangs, an older program, a program on trial that is woken over CAN, recovery over CAN, service hold with `tools/service.py`, Stop mode, dead crystal, bring-up console |

## Safety rules

- The outputs change only in the control tick. One place, `pwr.c`, decides about them.
- A reset at any moment does not cut the computer module. The expanders keep the outputs, and EN_MAIN goes high again before the start code clears the memory of the program. The board holds EN_MAIN for about 1 s, the emulator counts about 5400 instructions, less than 1 ms.
- After more than 3 such restarts in a row EN_MAIN stays low and the kit starts from the beginning. The count goes back to zero when the program has run for a while.
- A reset by the supply (power on or brown-out) always starts from the beginning. It clears the expanders, but a short dip can leave the memory as it was, so the record there is erased first. `handover.c` does this for the program and the boot loader.
- The carrier stays off for at least 10 s. The time that has passed is in the record as well, so a restart in between makes the pause neither shorter nor much longer.
- An output that was locked after too many trips stays locked over a restart of the microcontroller. FAULT_CLEAR with all bits, CHANNEL_SET with ON or CLEAR_TRIP, or a new start of the kit frees it.
- After three over-voltage events the kit stays off until FAULT_CLEAR comes from the service bus or the battery is disconnected. The count goes back to zero after one hour of running without one.
- Three restarts of the bus after a fault lock the kit in the same way. A bus that was lost while the battery was too low or too high counts apart, and ten of these in a row lock it. Both counts go back to zero after 10 minutes of good running.
- The watchdog of 500 ms is served only from the control tick, and only while the main loop has checked in within 2 s.
- SUP_OK is on only without a service hold, with a closed or never connected stop loop, no fault at all, a module that reports ready and asks for it, and a heartbeat within 3.5 s. It is off during every restart and update.
- The contact on J14 needs SUP_OK and a closed stop loop, the hardware sees to that. The bit MOTION_PERMITTED is calculated from both, so it is 0 on a kit without a stop switch. No input reads the contact itself.
- **LOOP_SEEN 0 does not prove that no stop switch is fitted.** A switch that is pressed when the battery is connected looks the same. The bit turns to 1 with the first closed loop.
- A host that repeats SHUTDOWN cannot hold the power for ever. The end is fixed with the first request: 300 s after it, or SHUTDOWN_TIMEOUT after STOPPING if the board has asked.
- If the expanders do not answer for 10 s or the converters fail for 10 s, the kit shuts down in order. A single missing result changes nothing, more than 5 % missing results count as a failed converter.

## Service bus

The CAN bus on J11 leaves the pod, so anybody can connect something there.

- Each link has its own service mode. What the module opens over the UART gives no right to the bus, and what the bus opens gives none to the module.
- Service mode from the bus opens only while the carrier is off and no start is planned, or while a service hold is on. It closes before a normal start gives the carrier power. Without it the bus can only read.
- The module can open its service mode at any time. It needs it for an older program and for the service hold.
- The event SERVICE_MODE names the link: source 1 is the UART, 2 is the bus.
- The key in SERVICE protects against accidents, not against people.

## Service hold

A module in recovery mode sends no message and may draw less than 0.3 A. In normal operation the board takes this for a dead computer: it restarts the carrier after 5 s of low current or after 180 s without a message (HOST_START_LIMIT), and locks it after three restarts. The service hold keeps the carrier on, so that the module can be flashed while RK-PWR feeds it. Opening the service mode alone changes none of these rules.

**Who can ask.** SERVICE_HOLD with START needs service mode on the same link, else the answer is NOT_ALLOWED. Then the state of the kit decides:

| State of the kit | Link | Answer to START |
|---|---|---|
| Off, or locked after failed starts | service bus (J11). The UART (J12) has no power then | OK. The next start is a held one. A second START begins the waiting time again |
| Carrier on, no HOST_STATE from the module since it came on | J12, with an adapter in the place of RK-NET | OK. The hold begins at once |
| Carrier on, the module has sent HOST_STATE | J12 | NOT_NOW |
| Carrier on | service bus | Service mode does not open there, so NOT_ALLOWED |
| Going on or off | any | NOT_NOW or NOT_ALLOWED |
| Locked after three over-voltage events | service bus | NOT_NOW. FAULT_CLEAR first |
| CHANNELS_AT_START without the carrier | any | NOT_NOW |
| Hold is on | any | NOT_NOW. It cannot be made longer |

So a kit that drives cannot get into the hold, not even by its own module. The board cannot tell an adapter on J12 from the module. A module that asks before its first HOST_STATE gets the hold as well, whatever else it has sent. Then nothing moves and no sensor is on, and the hold ends by the same rules.

**States.**

| State | PWR_STATE | Ends |
|---|---|---|
| Asked | `SERVICE_HOLD` with step 0. `timer`: rest of the 10 minutes | With the start of the kit: then the hold begins. With END, after 10 minutes or with a restart of the microcontroller: then nothing has happened, and the kit does not start because of it |
| On | `SERVICE_HOLD` with step 1 to 4, reason `SERVICE_HOLD`. `timer`: rest of the hold, or of the ignition delay if that is shorter | See the next table |
| Stop | `STOPPING`, reason `SERVICE_HOLD` or the reason of the stop | The hold is over when the bus goes off. If the wish to run is still there, the kit starts again as usual |

**What ends it.**

| Cause | What happens |
|---|---|
| END, from a link with service mode | Shutdown in order: the module is asked, then the power goes off. When the module stops by itself already, END makes that final: CANCEL gets NOT_NOW |
| SERVICE_HOLD_LIMIT, 2 h, 60 s to 4 h | The same. A smaller value counts at once, a larger one for the next hold. The time counts from the start of the bus |
| Switch, ignition delay, battery limit, SHUTDOWN of the module | As without a hold. CANCEL of the module after its own SHUTDOWN goes back to the hold with the rest of its time. The time runs on in between, so SHUTDOWN and CANCEL in turn give no longer hold |
| Over-voltage, heat, both fans, fault of the bus or of the converters | As without a hold. The start after it is a normal one |
| Over-current or missing power good of the carrier | The carrier restarts and is still held. After three restarts the kit is locked, and that ends the hold |
| Loss of the supply, a short dip as well | All off. The start after it is a normal one |
| Restart of the microcontroller | With the bus on the hold goes on with the rest of its time, and the outputs do not change. Service mode is closed and must be opened again. After more than three restarts in a row the bus goes off and the hold is over |

**While it is on.**

- SUP_OK stays low, so "motion permitted" stays open, whatever the module reports.
- All sensor and camera outputs are off. CHANNEL_SET switches a single one on, over a link with service mode only. The camera outputs also need a module that reports ready.
- The fans run at full speed while the module says nothing.
- The service bus may open its service mode although the carrier is on. Without that nobody could end the hold from there.
- RESET gets NOT_NOW. A new program of this board waits until the hold is over, and a program on trial is not judged by the silent module.
- The lamps RUN and ERR blink in turn. With a fault they blink together. The lamps are inside the pod.
- The event SERVICE_HOLD has the value 1 when it was asked for, 2 when it begins and 0 when it ends.

### Flash the module with RK-PWR

**Nobody has done this with real boards.** The hold was tested in the simulation and in the emulator only. J3, the USB socket for the flash, is not led out of the pod, so the lid is off. The way over J11 needs a CAN FD adapter with an isolated USB side and Linux.

1. The vehicle stands still, the drive computer is off.
2. Connect the adapter to the service CAN of the pod plug (J11 pins 3 and 4) and start it: `ip link set can0 up type can bitrate 500000 dbitrate 2000000 fd on`.
3. Switch the kit off with the switch at J11 pin 7 or with the ignition, and wait until it is off. After the ignition this takes a minute (IGNITION_OFF_DELAY) and the shutdown. A kit with neither of them: bridge J11 pin 7 to ground.
4. `python3 tools/service.py --can can0 hold`. It opens service mode and asks for the hold.
5. Switch the kit on again within 10 minutes. The tool reports "the carrier is on and stays on". The lamps RUN and ERR blink in turn. Now up to 2 h are left.
6. Connect the PC to J3 of RK-CAR and bring the module into recovery mode: hold S6, press and release S1, release S6 after 2 s. `lsusb` on the PC must show it. A running system can also do it by software, see [RK-CAR](../../electronics/rk-car/DESIGN.md).
7. Flash as in the [description of the software](../../software/linux/README.md). `service.py --can can0 status` shows the time that is left.
8. When the new system has started, or to stop: `service.py --can can0 end`. The kit shuts down and starts normally. The new system needs `rk1-powerd` by then, else the board restarts the carrier after 180 s as always.

If the time runs out in the middle of a flash, the power goes off and the flash must be repeated. Set SERVICE_HOLD_LIMIT higher before, if 2 h are not enough.

Without a CAN adapter: unplug the cable to RK-NET at J12 and connect a 3.3 V serial adapter with 921600 baud to pins 2 to 4. Leave pin 1 open. Start `service.py --uart /dev/ttyUSB0 hold` first and switch the kit on after it. The board listens there only while the carrier is on. With a module that draws little current that is about 11 s in each of its tries, so the tool sends the request all the time. A module that starts in the meantime does no harm, because it cannot talk to the board without RK-NET.

**The end is different on this way.** The adapter has the place of the module, so the board cannot ask the new system to shut down. After END it cuts the power 60 s later (SHUTDOWN_TIMEOUT), also while the system writes to its disk. So first shut the system down by hand with `sudo poweroff`, then send END. The board sees the low current and switches off after 8 s. `service.py end` refuses as long as the carrier draws 0.3 A or more. `end --force` is for a module without a system. Put the cable back after that, before the module is up again.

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

The program writes parameters 8 times at once, then once per minute. More requests get BUSY, because every write erases a page.

An image can have 110 KB. The rest of a slot holds its trailer with length, hash and signature. The download slot of the other board is larger, so its tool accepts files that are too long for this one. This board refuses them.

## First programming

1. Build with an own key, and keep the key file outside of the repository:
   ```
   mkdir -p ~/rk1-keys
   KEY=~/rk1-keys/KEY.pem                                    # private, never into git
   python3 tools/image.py new-key $KEY                       # prints PUBKEY
   make images PUBKEY=... RELEASE=1
   python3 tools/image.py factory build/rk-pwr-loader.bin build/rk-pwr.bin build/rk-pwr-factory.bin --key $KEY
   python3 tools/image.py sign build/rk-pwr.bin --key $KEY   # only for an update over the link
   ```
   The build with an own key deletes the factory file and the signature of an older build. `sign` and `factory` refuse a program or a boot loader that holds another public key than the one of the signature.
2. For the first power up of a board write `rk-pwr-bringup.bin` to 0x08000000 over J13 (SWD) and follow section 11 of DESIGN.md. Do not connect RK-NET. The console is on J12 with 115200 baud. `help` lists the commands with the step they belong to.
3. Check in the option bytes that DBANK is set.
4. Write `rk-pwr-factory.bin` to 0x08000000.
5. Protect the boot loader: write protection of bank 1, pages 0 to 15. The firmware does not do this itself.
6. Write the calibration gains (parameters of the current monitors) after the end of line test. The zero of each monitor is measured while its output is off.

`make images` without `RELEASE=1` uses the development key. **Everybody with these files knows that key.** A board with it accepts a program from anybody. `RELEASE=1` refuses it, and `make images` packs the factory file by itself only with this key.

## Update

**No program in this repository sends FW_BEGIN yet, only the tests do.** The boards and the boot loader are ready for it. Until such a program exists write new firmware over J13.

The module sends FW_BEGIN with hash and signature, FW_DATA, FW_END, then RESET. The kit stays on.

1. The program checks hash, signature and version, then restarts into the boot loader.
2. The boot loader checks again, copies the running program to the slot "previous" and the new one to its place. A power cut at any point leaves one whole program.
3. The new program is on trial. It confirms itself when for 30 s the module has talked to it and the converters and expanders have worked.
4. Without that it starts again after 120 s. After three tries the boot loader goes back to the previous program. The same happens when it hangs, with the watchdog.

Every start counts as a try, also after a loss of the supply, with one exception: a start of the sleeping board that comes only from the service bus while the kit stays off. So after an update leave the kit on until the module has talked for 30 s. Three short trips without that bring the old program back.

**An older program is refused**, also with a valid signature. FW_STATUS then says FAILED with the error OLDER. The version is major.minor.patch in the program itself, so nobody can change it without the key.

- The same version is taken once more.
- Service mode on the link of the FW_BEGIN allows an older one. The last FW_BEGIN counts, the mode may end during the transfer. The permission is for this one update.
- The boot loader compares again before it copies. It follows the same rule when it takes a program itself. There the bus may open service mode as well.
- The way back after a failed trial does not compare. The previous program may be older, that is its purpose.
- When the running program is damaged, the boot loader takes a good one from the download slot whatever its version is. A new download still compares with the header of the damaged one, so an older program needs service mode there too.
- RK-NAV has the same rule with the same code, `common/src/rk_version.c`.

**Raise the version for every program that leaves the desk.** Two programs with the same number cannot be told apart by this rule. Whoever can open service mode can still bring back an old signed program. The key of SERVICE is no secret.

If there is no copy of the old program, for example because it came over SWD without its trailer, there is no way back. The new program then stays although it did not confirm itself, and the event UPDATE has the value 6.

Loader and program share the record of `keep.h` and its checksum. If its layout changes, both must be written over SWD. That is the case for boards with a build from before the service hold: the record has grown from 40 to 44 bytes.

Without any good program the boot loader waits for one on the UART and on the service CAN bus. After 600 s it switches all off and sleeps until CAN or PWR_EN wakes it. PROTOCOL.md excludes updates over CAN for the running program. Only the boot loader accepts them there, because the UART needs a running module.

## Measured on the build

| Item | Value |
|---|---|
| Program | 43 KB flash of 110 KB, 16 KB RAM and 8 KB stack of 96 KB |
| Boot loader | 26 KB flash of 32 KB |
| Bring-up program | 21 KB flash |
| Stack | 2.6 KB used in the emulator with a signature check. The compiler reports give 2.8 KB for the deepest direct path. Interrupts add less than 1 KB |
| Control tick | 4300 instructions, about 51 us. The I2C bus adds 115 us on average and 245 us at most, because the tick waits for it. Load about 16 %, at most 30 % |
| Signature check | 5.6 million instructions between two services of the watchdog, about 70 ms at 170 MHz |

Times are counted instructions with 2 clock cycles each, not measurements.

## Good to know

- The first CAN frame that wakes a sleeping board is lost. Send the request twice.
- A kit without ignition wire that was switched off by the module starts again with PWR_EN, with a new connection of the battery or from the service bus.
- After the battery is connected the module gets its supply after 10 s. The board cannot know how long it was off. A restart of the microcontroller in this time does not change that.
- **Fans in the cold.** Both main fans rest until the module is above 5 °C and stop again below 0 °C. If the module says nothing, the warmest own sensor counts, and without any sensor the fans run. While they rest the module gets 90 W at most. The fans are rated from -20 °C (EX). Nothing in the program prevents a start below that, so do not start the kit there.
- There is no sensor for the outside temperature. The power limit uses the chip temperature minus 8 K as the air at the board. That is an estimate.
- Numbers marked "proposed" in `pwr.h`, `limits.h` and `fans.h` have no source in a document.

## What was not tried

| Item | State |
|---|---|
| Everything on a chip | Clocks, converters, timers, I2C, CAN FD, Stop mode and flash routines were compiled and run in the emulator. Its models were written from the same knowledge as the drivers, so they cannot find a wrong idea about a register |
| Facts from memory | Marked "(memory)" in the source: wake-up line of the RTC, clock choice of I2C1 and FDCAN, message memory of the FDCAN, start times of the converter, 25 kHz and 2 pulses for the fans. Compare them with RM0440, the datasheet and the fan before the first start. The addresses and temperatures of the factory calibration come from the public driver header of the maker |
| Short dips of the supply | The simulated chip keeps or loses its memory at a dip. What the real one does and how long the front end holds were not measured |
| Real power parts | The simulated converters, switches and loads use the numbers of DESIGN.md. Inrush, noise on the monitors and the time of the load dump cut are not known |
| Load of the interrupts | Counted, not measured. The board reports its own value in HEARTBEAT |
| CAN FD on a real bus | The bit rates of 500 kbit/s and 2 Mbit/s are a proposal |
| Life of the flash | The state of the kit is kept in memory that survives a reset, not in flash. The event log writes only on events, parameters at most once per minute after the first 8. 10,000 erases per page is a number from memory |
