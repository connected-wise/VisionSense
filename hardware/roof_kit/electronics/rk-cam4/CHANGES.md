# RK-CAM4 rev A: changes against the Antmicro GMSL deserializer

Base: `gmsl-deserializer` 1.0.4 (2025-10-09), copyright 2023 to 2025 Antmicro, Apache License 2.0. Date of the changes: 2026-12-23, items 14 to 18 on 2026-12-25.
The scripts in `scripts/` make every change from the untouched upstream files. Nobody has built or tested this board.

## 1. Summary

| | Upstream | RK-CAM4 rev A |
|---|---|---|
| Footprints on the board | 237 | 227: 31 parts and one stray test point removed, 22 parts added, 205 kept |
| Parts that upstream fits and this board does not | | 9: H1 to H4, R10, R12, R14, R58, R59 |
| Outline | 75.0 x 60.0 mm | same |
| FAKRA jacks, FFC connector, power connector | | same place, same part, J1 with tin contacts instead of gold |
| Mounting | Steel spacers soldered to the bottom, 6 mm high | Same holes, no spacers. M3 screws from the top into standoffs |
| I2C between the module and U7 | 100 ohm in each series position, two mux channels tied together | 0 ohm, one mux channel |
| Layers and stackup | 4 layers, 1.6 mm, finish "None", vias open | same, finish ENIG, vias filled and capped |
| GMSL and CSI-2 copper | | same, checked by `scripts/verify_copper.py` |
| Camera supply | 12 V from a boost converter or from J1, one shared feed | 12 V from J1, four switched and current-limited feeds |
| Frame sync | From the carrier over the FFC | From J7 (MFP2, MFP3). The FFC line to MFP0 and MFP1 stays |

## 2. Electrical changes

| No. | Change | Parts | Reason |
|---|---|---|---|
| 1 | Boost converter from 5 V to 12 V removed, with its LED, test points and series link | Out: U3, L17, D3, C14, C15, C16, C60, R28, R29, R30, R62, D18, R78, TP12, TP18 | The kit has a regulated 12 V camera bus |
| 2 | Current limiter on the 5 V of the FFC removed, with the transistor that switched it | Out: U6, C59, C23, R33, R34, R39, R42, Q1, R15, R16 | It only fed the boost converter |
| 3 | Net `+5V` removed, with its LED and test points. LED resistors R80, R81 and R82 now connect to `FFC_5V` | Out: D16, R77, TP11, TP19 | The net has no source any more |
| 4 | Quad camera power protector. Each PoC filter gets its own output | In: U9 MAX20087ATPA/VY+, C61 to C63 (input), C68, C69 (logic supply), R88 (current limit), R85, R86 (pull-ups), TP29 (EN), TP30 (INT) | A short on one coax must not take the other cameras down. Current and fault read-back over I2C |
| 5 | Output capacitor and clamp diode on each protected feed | In: C64 to C67 (1 uF, 100 V), D21 to D24 (PMEG3010CEJ) | The capacitor is in the typical circuit of the MAX20087. The diode clamps the negative swing of the PoC inductors when a coax is shorted |
| 6 | Frame sync input | In: J7 (JST SM04B-SRSS-TB), R83 (100 ohm), R84 (10 kohm pull-down) | Trigger from RK-NET, 3.3 V |
| 7 | R10 not fitted | R10 | The carrier GPIO on J6 pin 34 can no longer drive against J7 |
| 8 | R7, R75 and R76 changed to 4.99 kohm (were 470 ohm, 1.65 kohm, 1.65 kohm) | R7, R75, R76 | At 12 V the 470 ohm part would burn 0.21 W in a resistor rated 0.0625 W. At 15 V the 1.65 kohm parts would burn 0.10 W |
| 9 | R64 and R65 changed from 10 kohm to 4.99 kohm | R64, R65 | The enable pins of U4 and U5 sat at 6.0 V with 12 V input. Older AP62301 datasheets give 6.0 V as the limit, revision 4 gives 8.0 V. They now sit at 4.0 V, and at 5.0 V with 15 V input |
| 10 | R11, R13, R66 and R67 changed from 100 ohm to 0 ohm | R11, R13, R66, R67 | No buffer sits between U7 and the module. With the upstream values a low from U7 reaches the module at 0.86 V (calculated, typical case). The module takes up to 0.36 V as low (datasheet excerpt). With items 10 to 12 it is 0.22 V |
| 11 | Second I2C mux channel cut off | R12, R14 not fitted | Both channels were tied to one bus. The pull-up of the second channel added 1.5 mA. Pins 41 and 42 of J6 are now open, so mux channels 1 and 3 of RK-CAR do not reach this board |
| 12 | I2C pull-ups on the 1.8 V side not fitted | R58, R59 | U7 would have to sink up to 4.7 mA. Its datasheet gives 0.4 V at 4 mA (excerpt). The 10 kohm inside U8 is the pull-up now |
| 13 | Spacers not fitted | H1 to H4 | 6 mm spacers do not fit above RK-NET in the pod. Section 12 of DESIGN.md has the mounting |
| 14 | J1 order code 105430-1102 (was 105430-1202) | J1 | Tin contacts like J3 and J4 of RK-PWR. Same header, same pads. Needs tin crimp contacts |
| 15 | Full order codes of the inductors: MSS6132T-223MLC, 1210POC-682MRC, PFL1609-471MEW | L1 to L4, L5 to L8, L9 to L16 | The upstream codes lack tolerance and packing and cannot be ordered |
| 16 | Capacitors for 105 or 125 °C, same value and size | C1, C17, C18, C61, C62 (06033W106MAT2A). C21, C22, C24, C25 (GRM158C80G226ME01D). C36, C37, C38, C44, C54, C55 (GRM155C80J106ME11D). 29 x 0.1 µF (GRM155R71H104KE14D) | X5R ends at 85 °C. The text of C21, C22, C24 and C25 said X6S, but the code was an X5R part. DESIGN.md section 4 |
| 17 | Finish ENIG in the board file and the job file | | Upstream has "None" there |
| 18 | All 376 vias of 0.35 mm marked as filled with resin and capped with copper. The gerber zip holds order notes that ask for it | 32 of them sit in the solder pads of U7 (14), J6 (8), U9 (5), J1 (4) and U4 (1) | Upstream leaves them open. An open hole can draw the solder out of the pad. DESIGN.md section 11 |

## 3. Layout changes

- Tracks, vias and zones of the removed parts are gone, with 18 track and via ends that led nowhere afterwards.
- U9 and its parts sit on the left side, where the boost converter was. The script adds 179 tracks and vias.
- J7 sits on the right edge between H2 and J6.
- Items 14 to 18 move no copper, no hole and no part.
- No new copper comes closer than 0.5 mm to a GMSL or CSI-2 track. The reference planes under those tracks are the same.
- The solder paste openings of H1 to H4 on the bottom are removed. Holes, copper and mask are the same.
- Net classes, their assignments and the design rules are the same as upstream.

## 4. Marking and files

- The project is renamed from `gmsl-deserializer` to `rk-cam4` and converted to the KiCad 10 format.
- Title blocks, board name and revision are new. The silkscreen says "derived from Antmicro gmsl-deserializer".
- The Antmicro logo (N2) and the open hardware logo (N1) are removed.
- Upstream has a second footprint named TP24 on the 3.3 V net that is not in its schematic. It is removed. TP24 is now only the SDA test point.
- New silkscreen: polarity and "9-15 V" at J1, "FSYNC 3V3 IN" at J7, EN and INT, a field for a serial number.
- Artwork for photo-like renders on User.5 and User.9 is removed. The board file shrinks from 11.9 MB to 2.3 MB.
- The value text of J2 to J5 named a jack of another maker. It now matches the part number that upstream orders, TE 7-2287906-0.
- The library description of L1 to L16 belonged to other parts. It is corrected. The parts are the same, now with full order codes.
- The placement file lists only fitted parts. Unfitted parts and bare test points are left out, and `scripts/build.py` checks that it matches the BOM.
- Symbols, footprints and 3D shapes are in this folder, so the project opens without the Antmicro library. The FAKRA jacks have no 3D shape in the source library. The
  shape here is a plain box and tube with an assumed height.
- The four schematic parity rules of the board checker are raised from warning to error. All other rule settings are the upstream ones. Section 14 of [DESIGN.md](DESIGN.md) lists the rules that upstream ignores.

## 5. Not changed

- U7 MAX96724, its straps, crystal and supplies. Its capacitors have new order codes (item 16)
- The coupling capacitors, terminations and ESD arrays of the four GMSL2 inputs
- The PoC filter inductors, apart from the full order codes, and the damping resistors
- The ideal diode Q2, Q3, the fuse F1 and the clamp D1
- The converters U4 (1.8 V) and U5 (1.2 V), apart from items 9 and 16
- The I2C level shifter U8 with its supplies and enable. The resistors around it changed, see items 10 to 12
- The pinout of J6. Pins 34, 41 and 42 are open because R10, R12 and R14 are not fitted
