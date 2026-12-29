# Program of RF-PWR

The small program on [RF-PWR](../../electronics/rf-pwr/DESIGN.md): it switches the unit with the ignition, guards the car battery and lets the computer shut down before the supply goes.

**State: it has not run on a board.** The rules run in a simulation with a car, a converter and a computer. The image starts, sleeps, wakes up, switches and talks in a processor emulator. The settings of the converters, the CAN controller and the sleep mode come from memory of the reference manual and must be compared with it.

## What it does

| Event | Reaction |
|---|---|
| Ignition on | waits until the battery has 12.0 to 16.5 V for 3 s, then switches on |
| Ignition off for 1 s | tells the computer. Cuts 10 s after its last message, at the latest after 3 minutes |
| Ignition back within some seconds | everything goes on, as long as the computer has not begun to shut down |
| Battery below 11.0 V for 60 s, or below 9.5 V for 3 s | the same way down |
| Transistors above 105 °C | the same way down. Above 120 °C it cuts at once |
| Battery above 18 V, more than 40 A for 0.5 s, switch opens by itself, 24 V missing | cuts at once, tries again after 10 s |
| Three such faults in a row | stays off until the ignition was off once |
| Computer hangs while driving | nothing, the supply stays |
| Ignition off and everything done | sleeps, about 1 mA with the whole board |
| Reset of the controller while driving | the supply stays |

The limits are at the top of [pwr.c](src/pwr.c).

**Lights.** Green steady: running. Green slow: waiting or stopping. Red blinks the number of the reason: 1 ignition, 2 computer, 3 battery, 4 hot, 5 too much voltage, 6 too much current, 7 main switch, 8 converter.

## CAN

500 kbit/s, frames with 8 bytes, little endian, on CAN A together with the front radars.

| Identifier | From | Rate | Content |
|---|---|---|---|
| 0x6F0 | RF-PWR | 10 per second | state, reason, flags, starts in a row, battery in 10 mV (2 bytes), battery current in 10 mA (2 bytes) |
| 0x6F1 | RF-PWR | 1 per second | converter input in 10 mV, 24 V in 10 mV, seconds until the cut, degrees, version, 0 |
| 0x6F2 | computer | 1 per second | 1 running or 2 shutting down, then 0xA5 to be switched off |

Flags: 1 ignition, 2 on, 4 switch closed, 8 fault, 16 computer seen, 32 please shut down. Check that no radar uses these identifiers.

The radars send CAN FD on the same wires. RF-PWR has to read those frames too, otherwise it would destroy them. Its fast phase stands at 2 Mbit/s and must have the rate of the radars, `D_SEG1` and `D_SEG2` in [board.c](src/g4/board.c).

## On the Jetson

[host/rf-powerd](host/rf-powerd) reports to RF-PWR and shuts the Jetson down after 5 s of the flag "please shut down". It needs Python 3 only.

```bash
sudo install -m 755 host/rf-powerd /usr/local/bin/
```

```bash
sudo install -m 644 host/rf-powerd.service /etc/systemd/system/
```

```bash
sudo systemctl enable --now rf-powerd
```

The Jetson needs its CAN pins switched on first, see the wiki of the carrier board. `ip link show can0` must list the port. Without this program the supply goes 3 minutes after the ignition.

## Build and test

```bash
make
```

This runs the simulation, compares the pins with the board file, builds `build/rf-pwr.bin` and starts it in the emulator. Needed programs: see [common part](../README.md#build-and-test).
