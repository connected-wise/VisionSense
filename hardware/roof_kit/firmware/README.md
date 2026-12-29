# Firmware of the roof kit

Programs for the boards with a microcontroller, the common base, and the protocol for the programs on the computer module that talk to them.

**State: nothing here has run on a real board.** The tests below run on a computer and in a processor emulator. See "What was not tried".

| Folder | Content |
|---|---|
| [`rk-pwr/`](rk-pwr/README.md) | Program, boot loader and bring-up console of the power board |
| [`rk-nav/`](rk-nav/README.md) | Program and boot loader of the navigation board |
| [`rf-pwr/`](rf-pwr/README.md) | Program of RF-PWR in [revision F](../rev-f/README.md): ignition, battery limits, shutdown of the computer |
| `protocol/` | The messages of RK-PWR and RK-NAV. `protocol.yaml` is the only place to change them. `gen_protocol.py` writes the C header, the Python module, the test header and `PROTOCOL.md` |
| `common/pins/` | One header per board with pins, expander bits, multiplexer channels, scales, addresses and the letter of the board revision. Written by `common/gen_pins.py` from the board files. It accepts the STM32G474CET6 and the CET3, which is the same chip for 125 °C |
| `common/include/`, `common/src/` | Shared C parts without any hardware access |
| `common/stm32g474/` | Start code, linker script, clock, pins, reset cause, watchdog, crash record, flash and module UART |
| `common/base/main.c` | Smallest firmware for either board. It switches nothing on. Copy it to begin a board firmware |
| `common/tools/` | `fw_image.py` checks an image and prints its hash. `emulate.py` runs an image without a board |

## Build and test

```
cd hardware/roof_kit/firmware/common
make                     # tests, both images, emulator
make test                # host tests and protocol tests only
make image               # both images only
make BUILD=/some/folder  # output somewhere else
```

This covers the common part. Each board has its own `Makefile` with the same targets, see its README.

Needed: `make`, `gcc`, `python3` with PyYAML, `arm-none-eabi-gcc` with newlib, the KiCad symbol library for `gen_pins.py`, and the CMSIS headers for the core and for the STM32G4. The headers are not part of this repository. The build looks for them next to it, in `arm-software/cmsis_6` and `stmicroelectronics/cmsis-device-g4`. Set `CMSIS_CORE` and `CMSIS_DEVICE` for another place. The emulator needs the Python package `unicorn` and is skipped without it. `PYTHON_EMU` selects another Python for it.

| Test | What it does |
|---|---|
| `gen_pins.py --check`, `gen_protocol.py --check` | The generated files fit to the boards, the documents and the YAML file |
| `tests/test_gen_pins.py` | The pin generator must fail when a document or a board is changed |
| `tests/test_common.c` | All shared parts with address and undefined behaviour checks. Settings and event log lose power at every step of a write. A host that stores a new value every second for an hour gets 8 writes at once and then one per minute |
| `protocol/tests/test_protocol.py` | Random messages in both directions between C and Python, damaged streams, every single bit error, other versions, CAN FD pieces |
| `tests/test_image.py` | Starts the images in the emulator: messages, parameters, restart, missing crystal, crash record |

## A board firmware

```make
NAME     := rk-pwr
BOARD    := pwr
VERSION  := 0.1.0
APP_SRCS := $(wildcard src/*.c)
TESTS    := test_power
test_power_SRCS := tests/test_power.c src/power.c
include ../common/rk.mk
```

`make` then builds the host tests with the address checks and the image `build/rk-pwr.bin`. Host tests must not use files that include `rk_port.h`. Keep the logic in files without hardware access and pass functions to it.

| Part | Use |
|---|---|
| `rk_node` | The part of the protocol that is the same on both boards: INFO, HEARTBEAT, LOG, time request, GET, parameters, event log, service mode, ACK, repeated commands, rules for the service bus. The board gives callbacks for its own commands. Send with `RK_NODE_SEND(&node, RK_LINK_UART, IMU, imu, &msg)` |
| `rk_sched` | Tasks with fixed periods, run in table order from the main loop. Counts lost periods and measures the longest run |
| `rk_wdt` | Serves the hardware watchdog only while every task checks in |
| `rk_params` | Parameters of the YAML file with limits, kept in flash. `rk_node` answers BUSY when the host stores more often than 8 times at once and then once per minute, because every store erases a page |
| `rk_chip_temp` | Temperature of the chip from its factory calibration at 30 and 130 °C |
| `rk_store` | Data in flash with two copies |
| `rk_version` | Compares the versions of two programs in flash. Both boards and their boot loaders refuse an older program with it, except in service mode |
| `rk_evlog` | Event log in flash, 512 entries |
| `rk_log` | Text lines to the module. No floating point |
| `rk_ring`, `rk_cobs`, `rk_crc32` | Byte ring, framing, check sum |

## Programs on the module

Python programs import `protocol/python/rk_proto.py`. C and C++ programs compile `protocol/c/rk_link.c`, `common/src/rk_cobs.c` and `common/src/rk_crc32.c` and include `rk_link.h`. Both sides need no other library.

```c
rkp_rx_t rx;
rkp_frame_t frame;
rkp_imu_t imu;

rkp_rx_init(&rx);
if (rkp_rx_byte(&rx, byte, &frame) == 1 && frame.type == RKP_ID_IMU && rkp_imu_decode(&imu, frame.payload, frame.len) == RKP_OK)
    use(&imu, frame.time_ns);
```

## Memory

This is the map of the base image in `common/`. Both boards divide the flash for the running, the new and the previous program in their own way, their README files have the maps. Boot loader, settings and event log are at the same place everywhere.

| Address | Size | Use |
|---|---|---|
| 0x08000000 | 32 KB | Boot loader. The base image has none and starts here (`APP_OFFSET` 0) |
| 0x08008000 | 224 KB | Program that runs (`APP_OFFSET` 0x8000) |
| 0x08040000 | 224 KB | Slot for a new program |
| 0x08078000 | 2 x 2 KB | Settings, two copies |
| 0x08079000 | 16 KB | Event log |
| 0x0807D000 | 12 KB | Free for the board, for example calibration |
| 0x20000000 | 96 KB | Stack of 8 KB at the bottom, then the memory that survives a reset, then variables |
| 0x10000000 | 32 KB | Fast memory for code marked `RK_CCM_CODE` |

An image can have 224 KB. It ends below 0x08040000 in every case, so writes to the settings, the event log and the new program go to the other bank and do not stop the processor. The flash driver refuses every address in the lower bank. The stack lies at the bottom, so an overflow gives a fault and does not damage data.

## Notes for the board firmware

- Used by the common part: USART1, DMA1 channels 1 and 2, SysTick, the independent watchdog. Interrupt priorities 1, 4 and 6 are taken by SysTick, USART1 and the DMA.
- `service_allowed` decides who may open the service mode. On a bus that leaves the pod the answer must depend on the state of the board. Each link has its own service mode. Ask `rk_node_service` with the link that a command came from, never for all links together. `rk_node_service_end` closes it early.
- `rk_params_save` and `rk_evlog_flush` can block the main loop for the time of a page erase, about 25 ms. Fast sampling must run from interrupts or DMA.
- `rk_pins_start` sets the start mode of every pin. The board switches a pin to its run mode with `rk_pin_run` when the rail behind it is up.
- RK-PWR: 13 fault lines at the input expander have no resistor. The firmware must switch on the pull-ups in the expander (`RK_INEXP_PULLUPS`).
- RK-PWR: write the output register of an expander before its direction register. The output latches are high after power on.
- RK-PWR: the reset pins of the 16 bit expanders are tied to 3.3 V. A blocked I2C bus can only be freed with clock pulses on SCL.
- RK-PWR: the expanders keep their outputs over a restart of the microcontroller, and the board holds EN_MAIN for about 1 s. A restart must be shorter than that.
- RK-PWR: the current monitors and thermistors have power only while the bus is on. Their values mean nothing before that.

## What was not tried

| Item | State |
|---|---|
| Everything on a chip | No board exists. Clock, flash, UART, DMA, watchdog and crash record were only compiled and run in the emulator, which models them in a simple way |
| Numbers from memory | Alternate function numbers, PLL limits, watchdog divider. The flash keys and the DMA request numbers 24 and 25 were found in search excerpts for the STM32L4 family only. Compare all of them with RM0440 and the datasheet before the first start |
| Numbers from search excerpts | 4 wait states at 170 MHz, two banks of 256 KB with pages of 2 KB when DBANK is set |
| Two flash banks | The code needs the option bit DBANK set, which is the state from the factory as far as known. Otherwise it writes no settings and no events |
| Boot loaders | Each board has one. Their logic was tested with power cuts on a computer, their images only in the emulator |
| Service CAN bus | The pieces of a frame are tested on a computer. RK-PWR has a driver for the CAN controller that ran only in the emulator. The bit rates of 500 kbit/s and 2 Mbit/s are a proposal, no document gives them |
| Life of the flash | 10,000 erases per page is a number from memory. The limit for storing settings is made for it |
| Signal quality at 921600 baud | Not measured |
