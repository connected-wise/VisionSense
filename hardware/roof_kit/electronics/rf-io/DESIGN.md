# RF-IO design

RF-IO sits in the computer box of [revision F](../../rev-f/README.md), behind the carrier board. It gives every load its own fuse, makes 12 V for the radars and joins the CAN wires. It has no program.

| Item | Value |
|---|---|
| Revision | A, 29 December 2026. **Never built.** Calculated and checked by design rules |
| Size | 130 x 44 mm, 4 layers, 1.6 mm, 35 µm copper outside |
| Mounting | four M3 holes, 122 x 36 mm apart, 8 mm spacers from the floor of the box |
| Input | 24 V from RF-PWR, 10.5 A at most |
| Parts | 71 with holes, test points and fiducials, all on top |
| Files | [schematic](rf-io-schematic.pdf), [gerbers](fab/rf-io-gerbers.zip), [order notes](fab/rf-io-order-notes.txt), [parts list](fab/rf-io-bom.csv), [placement](fab/rf-io-placement.csv) |
| Source | [rf_io.py](rf_io.py), stored tracks [rf-io.ses](rf-io.ses) |

![Top side](rf-io-top.jpg)

## Outputs

| Plug | Load | Fuse | Worst load |
|---|---|---|---|
| J3 | carrier board, 24 V | F1, 15 A mini blade, to replace by hand | 7.8 A |
| J8 | lidar, 24 V | F2, resettable, 1.85 A, at 70 °C 1.07 A | 1.2 A, only in deep cold |
| J9, J10 | fans, 24 V | F3, F4, resettable, 1.1 A, at 70 °C 0.63 A | 0.4 A |
| J4 to J7 | radars, 12 V | F5 to F8, resettable, 1.1 A, at 70 °C 0.63 A | 0.4 A |

The lidar takes 28 W only for its start in deep cold, when F2 holds its full 1.85 A. In the heat it needs 20 W, 0.83 A. Sources: [2920L](https://littelfuse.com/%7E/media/electronics/datasheets/resettable_ptcs/littelfuse_ptc_2920l_datasheet.pdf.pdf) and [1812L](https://www.littelfuse.com/products/fuses-overcurrent-protection/polyswitch-resettable-pptc-devices/surface-mount-polyswitch-resettable-pptc-devices/1812l/1812l110-33).

**12 V.** U1 (LMR51460) makes 12.0 V. It starts when the 24 V are above 17.6 V. The converter and its copper come from the older board [RK-PWR](../rk-pwr/DESIGN.md).

**Fans.** The carrier board controls them over J11. If its wire is off or the computer is dead, the fans run at full speed.

## CAN

| Bus | Plugs | End |
|---|---|---|
| CAN A | J2 from RF-PWR, J4 and J5 front radars, J12 to the carrier board | 60 ohm here, JP1 and JP2 |
| CAN B | J6 and J7 rear radars, J13 to the carrier board | 60 ohm here, JP3 and JP4 |
| CAN of the car | J2 to J14, only wired through | none, the car has its own |

The branches are at most 0.6 m long, so one end in the middle does for 500 kbit/s and 2 Mbit/s. That is a rule of thumb, look at the signal with an oscilloscope. Each jumper stands for 120 ohm. Measure 60 ohm between high and low with everything connected and off. If it is less, a radar or the carrier board has its own resistor: open one jumper for each.

## Plugs

| Plug | Contacts | Type |
|---|---|---|
| J1 | 1 and 2 +24 V, 3 and 4 minus | Mini-Fit Jr., 4 contacts |
| J2 | 1 CAN A high, 2 low, 3 CAN of the car high, 4 low | Micro-Fit 3.0, 4 contacts |
| J3 | 1 +24 V, 2 minus | Mini-Fit Jr., 2 contacts |
| J4 to J7 | 1 +12 V, 2 minus, 3 CAN high, 4 CAN low | Micro-Fit 3.0, 4 contacts |
| J8 | 1 +24 V, 2 minus | Micro-Fit 3.0, 2 contacts |
| J9, J10 | 1 minus, 2 +24 V, 3 speed, 4 control | Micro-Fit 3.0, 4 contacts |
| J11 | 1 minus, 2 speed 1, 3 speed 2, 4 control | Micro-Fit 3.0, 4 contacts |
| J12, J13, J14 | 1 high, 2 low | JST GH, 2 contacts |

The plugs for radars, RF-PWR and fans have the same shape. Mark both ends of every cable. A radar in a fan socket gets 24 V the wrong way round. The fan sockets are therefore on the other edge of the board.

## First start

1. No short between plus and minus of J1, J3 and J8.
2. Laboratory supply at J1, limit 0.2 A. Raise it slowly: 12 V come up at about 17.6 V, both green lights on.
3. 24 V, load of 2 A at the 12 V test point for 30 minutes. L1 and U1 below 100 °C.
4. Short J4 for a moment. The other three radar plugs keep 12 V, J4 comes back after it has cooled down.
5. Check 12 V at J4 to J7 and 24 V at J8 to J10 with a meter before anything is plugged in.

## Check before ordering

| Part | Look for |
|---|---|
| Radar that you buy | supply 12 V, plug, its own CAN resistor, rate of the fast phase |
| Carrier board | CAN pins, fan plug signals: open drain control, 3.3 or 5 V |
| LMR51460 | enable threshold, resistor for 400 kHz |
| 3568, 1812L110/33MR, 2920L185DR | hole pattern, hold current at 70 °C |

## Make it again

```bash
cd hardware/roof_kit/electronics/tools
```

```bash
python -m kigen.build ../rf-io/rf_io.py --reuse-route
```

Copy `rf-io.ses` to the work folder as `b.ses` first, see [tools](../tools/README.md). After a change of parts or nets build without `--reuse-route`.
