# Firmware of RK-NAV

The program for the STM32G474 on the navigation board: time from GNSS, camera trigger, IMU, receiver, link to the module and firmware update. It implements section 12 of [DESIGN.md](../../electronics/rk-nav/DESIGN.md) and the messages of [PROTOCOL.md](../protocol/PROTOCOL.md).

**State: nothing here has run on a board. No board exists.** All results below come from a simulation on a computer and from a processor emulator. Read "What was not tried" before the first start.

## Build and test

```
make                                  # host tests, firmware, boot loader, one file with both
make test                             # host tests only
make emulate PYTHON_EMU=/path/python  # both images on the emulated board, needs the Python package unicorn
make coverage                         # host tests with gcov
make faults                           # puts faults into a copy, the host tests must find them
make check                            # cppcheck
make BUILD=/some/folder ...           # output somewhere else
```

Needed: what [firmware/README.md](../README.md) lists. Signing needs the Python package `cryptography`.

| File in `build/` | Address | Use |
|---|---|---|
| `rk-nav-factory.bin` | 0x08000000 | Boot loader and firmware, for the first programming over SWD |
| `rk-nav.bin` | 0x08008000 | Firmware, for an update over the link |
| `rk-nav-boot.bin` | 0x08000000 | Boot loader alone |

`make factory PUBKEY=... RELEASE=1` builds the factory file for boards that leave the desk. The key is only in the boot loader, and the firmware needs no signature for the first programming. The default key is a development key that everybody can read in `tools/sign_image.py`. With `RELEASE=1` the build refuses it.

**The boot loader must be on the chip before the pod is closed.** SWD and BOOT0 cannot be reached behind the metal cover.

## Size and load

| Item | Value | From |
|---|---:|---|
| Firmware | 47.7 KB of 222 KB | linker |
| Boot loader | 21.8 KB of 32 KB | linker |
| RAM with an 8 KB stack | 52.2 KB of 96 KB, boot loader 17.8 KB | linker |
| Stack that was never used | 5.0 KB of 8 KB | emulator |
| Interrupts | 247 timer, 199 IMU, 276 link, 1000 tick per second | emulator, all outputs on except raw data |
| Longest timer interrupt | 780 instructions, about 5 to 9 µs | emulator, time estimated |
| Instructions per second | 0.09 million in interrupts, 2.6 million in all | emulator, the chip has 170 million cycles per second |

## What it does

| Part | Files | Function |
|---|---|---|
| Supply | `nav.c` | Pins towards receiver and IMU stay inputs until 3V3A_PG is high. A rail that fails is switched off and on again |
| Time | `timebase.c` | Measures the crystal against the PPS with a filter for phase, frequency and drift. Uses the pulse error that the receiver reports in xPPSOffset |
| Trigger, own PPS | `pulse.c` | Plans every edge from the last PPS. The timer makes the edge, an interrupt never does |
| Switch PPS_SEL | `mux.h` | Changes the source only while both pulses are low |
| Receiver | `gnss.c`, `sbf.c` | Finds the baud rate, sends the setup, checks every answer, reads the data, resets a receiver that hangs |
| IMU | `imu.c` | Setup, one reading per data ready edge with the time stamp of the timer, restart if it stops |
| Health | `health.c` | Voltage, temperatures, fault bits with delays, LEDs |
| Link | `nav.c` | All messages of the board, corrections to COM2, raw data back |
| Update | `update.c`, `bootlog.c`, `boot/` | New image over the link, signature, trial, way back |
| Registers | `hw_*.c`, `main.c` | Everything that touches the chip |

### Time

The trigger and all time stamps use one time line. It follows the PPS and never moves faster than 10 µs per second, so no edge jumps after the first lock. The first lock makes one step from the free running time to TAI. While HOST_STATE says RECORDING this step waits.

| State | Meaning | LED SYNC |
|---|---|---|
| FREE_RUN | No time yet, or the holdover was longer than the limit | Short flash every 2 s |
| ACQUIRING | Good pulses, not enough of them yet | Fast blink |
| LOCKED | Ten good pulses, estimated error (one sigma) below 35 ns | On |
| HOLDOVER | GNSS is gone, the board keeps the time | Slow blink |

- A pulse that is more than 50 ppm away from the expected place is rejected. If the PPS jumps and stays there, the board keeps its own time until ten pulses in a row agree.
- The PPS is found by its distance of one second and by the xPPSOffset block that follows it. Other edges on the wire do not disturb this, except the case "Edges close before the PPS" below. More than 20 edges in 0.1 s switch the capture off for up to a second, so that a loose wire cannot fill the processor. The fault PPS_NOISE says so. It stays for 10 s after the last stop. With random edges this begins at about 80 per second, see the table below. The trigger goes on with the time it has, but the lock is lost.
- **How long the receiver takes from the PPS to its xPPSOffset block is not known.** The reference guide gives no number, so the board measures it. It uses blocks that come up to 500 ms after the pulse. TIME_STATUS follows after the block, so it comes as late as this.
- A crystal that is more than 50 ppm off never locks. If it drifts over this limit while locked, the board goes to HOLDOVER and sets PPS_JITTER.
- Pulses that never fit together for 15 s set PPS_MISSING.
- With TRIGGER_RATE 0 the timer holds the trigger low. A pulse that was already planned does not come out.
- In holdover the last frequency stays. The last drift fades out with 60 s, because a temperature ramp does not go on for ever.
- A pulse without a fresh time in the receiver counts as holdover, although the PPS still comes.
- The receiver stamps every trigger edge (EVENTA) and the own PPS (EVENTB). If EVENTB shows a wrong second twice, the board corrects its second.

### Update

**No program in this repository sends FW_BEGIN yet, only the tests do.** The board and the boot loader are ready for it. Until such a program exists write new firmware over J4, with the metal cover off.

1. Sign the image with your key, which lies outside of the repository: `KEY=~/rk1-keys/KEY.pem`, then `tools/sign_image.py build/rk-nav.bin --key $KEY`. How to make a key: [software-integration.md](../../docs/software-integration.md#12-updates-and-keys).
2. Send FW_BEGIN, FW_DATA and FW_END. The running firmware writes the download slot. FW_STATUS says READY.
3. Send RESET. The boot loader checks hash and signature, exchanges the two slots and starts the new image on trial.
4. The new image confirms itself after 30 s with the module, the IMU and the receiver, or after 120 s with the module alone.
5. Without this the loader brings the old image back after three starts.

A loss of power at any moment is allowed. RESET with mode BOOT_LOADER, or a chip without a good image, leaves the loader on the link, where it takes an image by itself.

**An older image is refused**, also with a valid signature. FW_STATUS then says FAILED with the error OLDER. Service mode allows it if it is open when FW_BEGIN comes. The boot loader compares again, and it follows the same rule when it takes an image itself. The way back after a failed trial does not compare. When the run slot holds no image that can start, the loader takes a waiting image whatever its version is, but a new download still compares with the header in the run slot. The same version is taken once more, so raise the version for every image that leaves the desk. RK-PWR has the same rule with the same code, `common/src/rk_version.c`.

PARAM_SET stores 8 times at once, then once per minute. More requests get BUSY, because every write erases a page.

## Results of the simulation

Crystal with offset, drift, noise and temperature, PPS with 20 ns noise, receiver with its command dialogue, link at its real speed. Program: `tests/test_time.c` and `tests/test_nav.c`.

| Question | Limit | Result |
|---|---:|---:|
| First trigger edge from the true second, locked | 100 ns | 70 ns at most in 20 random crystals, 10 to 14 ns rms in the single runs |
| First trigger edge from the PPS edge, that has 20 ns of noise itself | 100 ns | 100 ns at most in 6,727 seconds. An earlier run with other random numbers had 112 ns and 2 of 6,726 seconds over the limit, so **single seconds over the limit are possible** |
| From the true second, 3 K per minute back and forth | 100 ns | 79 ns, 98 ns in an earlier run. From the PPS edge **121 ns** |
| 1 to 150 extra edges per second on the PPS wire, evenly spread, **time filter alone** | 100 ns | 65 ns, no lock lost |
| 40, 60 and 80 random edges per second, whole program, 600 s each | 100 ns | Trigger stamps 29 ns at most, no lock lost, capture never stopped. By calculation 80 per second give one stop in 15 minutes |
| 100 random edges per second, whole program, 600 s | 100 ns | Trigger stamps 21 ns at most, capture stopped 7 times, **not locked for 69 s** |
| 120 random edges per second, whole program, 600 s | 100 ns | Trigger stamps 23 ns at most, capture stopped 38 times, **not locked for 331 s** |
| 150 random edges per second, whole program, 600 s | 100 ns | Capture stopped 294 times, **not locked for 599 s**. PPS_NOISE says why |
| xPPSOffset block 3 to 450 ms after the PPS, also when it gets 200 ms later while locked | 100 ns | 49 ns, no lock lost |
| From the true second, warm-up of the crystal while locked | 100 ns | **274 to 308 ns, over the limit** |
| IMU samples lost, 60 s with raw data, corrections and a main loop blocked for 25 ms three times per second | 0 | 0 of 11,952 |
| Same with the main loop blocked for 200 ms every 2 s | 0 | 0 |
| Trigger edges lost in the same runs | 0 | 0 |
| Error of the IMU time stamp, locked | - | 22 ns at most in the run with full load, 80 to 101 ns with 3 K per minute |
| Load of the link up, normal | 15.4 % calculated | 15.3 % |
| Load of the link up with raw data | 24.8 % calculated | 19.4 %, 19.6 % in the worst second |
| Pulses on the PPS cable, GNSS lost and back | no missing or double pulse | 0.99999 to 1.00001 s apart, 0 glitches |
| Time to the lock, cold start of a receiver in factory state | - | 27 s |

If the receiver stops without a warning, or one of its pulses is missing, **one pulse is missing on the PPS cable**. The board cannot know it before the second is over. The next pulse is its own. In the same way one wrong pulse of the receiver is on the cable before the board can reject it.

### Holdover

Worst of 8 runs, error in µs, with 0.5 ppm/K and 0.5 K per minute as in the [timing analysis](../../analysis/README.md). The analysis gives 10 µs (lidar) after 69 s and 50 µs (cameras) after 155 s.

| Seconds without GNSS | 10 | 30 | 69 | 100 | 155 | 300 |
|---|---:|---:|---:|---:|---:|---:|
| Constant temperature | 0.05 | 0.18 | 0.56 | 0.9 | 1.7 | 3.6 |
| Ramp starts at the loss, as in the analysis | 0.23 | 2.0 | 10.1 | 21.2 | 50.8 | 189 |
| Ramp was there and goes on | 0.06 | 0.39 | 3.2 | 8.4 | 25.8 | 129 |
| Ramp stops at the loss | 0.24 | 1.8 | 7.6 | 13.9 | 26.9 | 64.6 |
| Ramp turns at the loss | 0.48 | 3.7 | **17.7** | 35.0 | **77.3** | 253 |

The numbers change by a few percent with the random numbers. The last row is worse than the analysis. A real crystal can be better or worse, its curve was not measured.

### Update and target images

- `tests/test_boot.c` cuts the power at each of the 7,746 flash writes of an update and its way back, 12,270 cuts in all. The board always starts, and always with a whole image.
- `tests/test_image.py` runs the real images in the emulator: cold start to a locked trigger, trigger switched off while an edge waits in the timer, update, an image that hangs, a wrong key, the loader on the link, an empty chip.
- `make coverage` runs 97.6 % of the 2,110 lines without hardware access and 78.6 % of their branches. Not run are ways out after a broken flash and some rare cases, for example the flag for a late trigger. `hw_*.c`, `main.c`, `boot/main.c` and `boot/boot_flash.c` run only in the emulator, their coverage was not measured.
- `tests/test_faults.py` puts 23 faults into a copy of the code, one after the other, for example a boot step that is noted before its copy, a missing signature check and a wrong sign of xPPSOffset. The tests find all 23.

## What was not tried

| Item | State |
|---|---|
| Everything on a chip | No board exists. The emulator models the registers in the way this code reads them. It cannot find an error in this reading |
| Numbers from memory | DMA request numbers, flash keys, WHO_AM_I 0x6F of the IMU, alternate functions of the pins. Marked `MEM` in the code. Compare them with RM0440 and the datasheets first. The compare modes of the timer and the inner channels and factory calibration of the ADC come from the public driver headers of the maker |
| A real receiver | Command names and data offsets come from its reference guide. The simulated receiver was written from the same guide. Check the setup, the meaning of the time in xPPSOffset, its delay after the PPS and the start time |
| Edges close before the PPS | An extra edge that comes every second in the last 50 µs before the PPS can be taken for the PPS. The error is then up to 50 µs and the board does not see it |
| Axes of the IMU | The table `mount` in `src/imu.c` leaves the axes as they are. **Confirm it by turning the board** before anybody uses the IMU data |
| Limits of the faults | Input 10 to 13.5 V, board 85 °C, chip 100 °C are proposals |
| Quality of the crystal | Noise and temperature curve are assumptions |
| Clock for the IMU on PB2 | Not implemented. The kernel driver has no registers for it, and every sample has a time stamp anyway |

The receiver firmware 1.0.1 gives only the diagonal of the covariances. The other values are sent as NaN.

## First start

1. Compare every `MEM` value with the manuals.
2. Program `rk-nav-factory.bin` over SWD. LED FAULT stays on without an antenna, and it blinks after one minute without the module.
3. Read the INFO and NAV_HEALTH messages. The fault bits say what is missing.
4. Connect the antennas with free sky. In the simulation SYNC is on 12 s after the receiver has its first PPS.
5. Read the line "xPPSOffset comes up to ... ms after the PPS". It is in the log at every lock. **Above 400 ms the reserve is small, then the 500 ms (`TB_BLOCK`) must be checked again.**
6. Compare TP7 and TP8 with a scope, as DESIGN.md section 11 says. This also shows an extra edge just before the PPS.
7. Remove the antennas and watch the PPS cable for two minutes.
8. Open until a program that sends updates exists: send an update, then one with a wrong signature.
