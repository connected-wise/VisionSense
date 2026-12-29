# RF-PWR design

RF-PWR sits in the power box of [revision F](../../rev-f/README.md), between the car battery and the bought 12 to 24 V converter. It protects everything behind it from the car, switches with the ignition, and passes the 24 V on to the computer box.

| Item | Value |
|---|---|
| Revision | A, 29 December 2026. **Never built.** Calculated, checked by design rules, the program ran in an emulator |
| Size | 119 x 67 mm, 4 layers, 1.6 mm, 70 µm copper on all layers |
| Mounting | four M3 holes, 111 x 59 mm apart, 5.5 mm above the floor of the box. Gap pad of 6 mm under Q1 to Q3 |
| Input | 12 V car battery, 28 A at most |
| Parts | 125 with holes, test points and fiducials, all on top |
| Files | [schematic](rf-pwr-schematic.pdf), [gerbers](fab/rf-pwr-gerbers.zip), [order notes](fab/rf-pwr-order-notes.txt), [parts list](fab/rf-pwr-bom.csv), [placement](fab/rf-pwr-placement.csv) |
| Source | [rf_pwr.py](rf_pwr.py), stored tracks [rf-pwr.ses](rf-pwr.ses), calculation [calc.py](calc.py) |
| Program | [firmware/rf-pwr](../../firmware/rf-pwr/README.md) |

![Top side](rf-pwr-top.jpg)

## How it works

```mermaid
flowchart LR
  J1["J1, J2<br/>battery"] --> D["D1, D2<br/>clamp"] --> Q["Q1, Q2 main switch<br/>Q3 against backflow"] --> S["Shunt<br/>1 mOhm"] --> J4["J4, J5<br/>to the converter"]
  LTC["U1 LTC4364"] --- Q
  MCU["U4 STM32G474"] -->|"OFF"| LTC
  IGN["J3 ignition"] --> MCU
  MCU ---|"CAN A"| J8["J8 to RF-IO"]
  J6["J6 24 V from<br/>the converter"] --> J7["J7 24 V to<br/>the computer box"]
```

The protection is pure hardware. The LTC4364 holds the output down during a load dump, limits the current and blocks swapped battery wires, also without a program. The input stage and its copper come from the older board [RK-PWR](../rk-pwr/DESIGN.md), with new limits. The controller only adds the ignition, the battery limits and the talk with the computer.

## Values

Lower and upper values cover the tolerance of the parts.

| | Value |
|---|---|
| Switches on from | 7.6 V |
| No start above | 18.7 V (17.9 to 19.4) |
| Output held below | 19.2 V (18.4 to 19.9). The converter must take 20 V |
| Current limit | 45 to 55 A |
| Load dump of 101 V | cut after 0.6 to 2.2 ms, transistors inside their safe area |
| Loss | 3.6 W at 13.5 V and 21 A, 6.3 W at 10.5 V and 28 A |
| Transistors | 94 °C with the box floor at 70 °C |
| Current from the battery with everything off | 1.1 mA |

`python calc.py` prints them all and stops with an error if one no longer fits.

If the controller resets, a capacitor keeps the switch closed until the program runs again. The computer does not notice.

## Plugs

| Plug | Contacts | Type |
|---|---|---|
| J1, J2 | battery plus, minus | M5 stud, 2.2 Nm |
| J3 | 1 ignition, 2 CAN of the car high, 3 low | Micro-Fit 3.0, 3 contacts |
| J4, J5 | plus, minus to the converter | M5 stud, 2.2 Nm |
| J6 | 1 and 2 +24 V, 3 and 4 minus, from the converter | Mini-Fit Jr., 4 contacts |
| J7 | the same, to the computer box | Mini-Fit Jr., 4 contacts |
| J8 | 1 CAN A high, 2 low, 3 CAN of the car high, 4 low | Micro-Fit 3.0, 4 contacts |
| J9 | debugger, 10 pins, 1.27 mm | |
| JP1 | closed: always on, for tests without a program | |
| JP2 | closed: 120 ohm at the end of CAN A | open for revision F |

## First start

Use a laboratory supply with a current limit and no converter connected.

1. Resistance between J1 and J2, and between J4 and J5. No short.
2. 12 V, limit 0.1 A, JP1 open. 3.3 V at the test point, below 60 mA. The output stays at 0 V.
3. Swap plus and minus at 12 V. No current above 5 mA.
4. Load the program over J9, 12 V on J3 contact 1. After 3 s the output comes. Green light on.
5. Raise the supply slowly. The output must stop between 18.4 and 19.9 V.
6. Resistor or electronic load, 10 then 28 A for 30 minutes on a cold plate. Compare the thermistor with an infrared camera.
7. Raise the load for a moment to 60 A. The switch must cut within milliseconds. The program then waits 10 s before it tries again.
8. Connect the converter, then the computer box. Never the other way round.

A load dump test needs a pulse generator of a test house.

## Check before ordering

Most values come from search excerpts of the data sheets or from general knowledge, as in the older boards. Open the full data sheet for these:

| Part | Look for |
|---|---|
| LTC4364-2 | thresholds of UV, OV, FB and the current sense, timer currents |
| IPB048N15N5LF | safe area at 100 °C case, the limit during a load dump |
| 7466005R | hole pattern, current of the M5 studs |
| NUP2105L, TCAN3413 | pin order |
| Converter that you buy | input up to 20 V, how much capacitance at its input (calculated up to 5 mF) |

## Make it again

```bash
cd hardware/roof_kit/electronics/tools
```

```bash
python -m kigen.build ../rf-pwr/rf_pwr.py --reuse-route
```

Copy `rf-pwr.ses` to the work folder as `b.ses` first, see [tools](../tools/README.md). After a change of parts or nets build without `--reuse-route`.
