# Ordering the five boards

What to put into the order form, which files to send, what the maker must confirm, and in which order to have the boards made.

No board has been built. The numbers come from the board files and from the scripts in [tests](tests/README.md). What a maker can do comes from search excerpts, so the answer of the maker counts. RK-CAB is paused and is not ordered.

One rule for all files: the order notes beside each board count when they and a data file disagree. All five boards have them, also inside the gerber zip.

## Order and quantity

| Step | Board | Bare | Assembled | The kit needs | What it is tested with |
|---:|---|---:|---:|---:|---|
| 1 | RK-CAR | 5 | 2 | 1 | Laboratory supply at 23.5 V, no module. Then the module at 100 W or less |
| 2 | RK-NET | 5 | 2 | 1 | Bench supply at 12 V, then on the running RK-CAR |
| 3 | RK-PWR, revision B | 5 | 2 | 1 | Laboratory supply and electronic load. It feeds RK-CAR only after its own bring-up |
| 4 | RK-CAM4 | 5 | 3 | 2 | The running RK-CAR and one camera |
| 5 | RK-NAV | 5 | 2 | 1 | Bench supply at 12 V and two antennas, then on RK-NET |

Rules for the order:

1. **RK-CAR first, without module** (finding SYS-13). Do steps 1 to 9 of [its bring-up](rk-car/DESIGN.md) with a laboratory supply and a load. The computer module goes in last, after the loss of U11 has been measured.
2. **RK-NET can be ordered in the same week as RK-CAR.** Its link test needs a running RK-CAR as the PCIe host. Steps 1 to 5 of its bring-up run alone.
3. **Gate: step 8 of the bring-up of RK-NET** (finding NET-4). The link between U1 and U2 through T5 has never been tried with these two chips. It must hold 1000 Mbit/s for 24 hours without an error and come up in 100 cold starts. Power up one RK-NET and keep the second one in its bag until then. Order no more RK-NET and no other board before the test has passed.
4. If the gate costs too much time, only RK-PWR should be pulled forward. A new RK-NET would not change it. This is our judgement, not a test result.
5. Put only one new board into the chain at a time. Keep the camera outputs of RK-PWR off until its firmware holds the camera rule (finding SYS-4).

Five bare boards are usually the smallest lot. The boards that are not assembled are for a repair, for trial soldering and for a cut through a filled via.

## Before you pay

| Check | Boards | Why |
|---|---|---|
| Buy one ASP-184329-01 and one ASP-184330-01 and push them together by hand. The boards must stand 10 mm apart | RK-CAR, RK-NET | One distributor lists the two genders the other way round |
| Open the Molex drawings of 105310-2210 and 105308-2210: pin holes 1.2 mm, peg hole 1.3 mm, key | RK-NET, RK-NAV | The key is confirmed by an excerpt, the hole pattern is not |
| Open the Molex drawing of 105314-1112: black, tin, pin 1, pegs | RK-PWR | The code comes from distributor lists only |
| Ask Molex for 203456-0008: stock, lead time, drawing of the three ribs | RK-CAR | No shop was found that lists it |
| Lay the receiver U4 on a 1:1 print of its footprint | RK-NAV | The footprint was drawn by hand from one manual |
| Have the answer of the camera maker about the driver for the software version of the module. The questions are in [bom/README.md](../bom/README.md) | RK-CAR, RK-CAM4 | Without a driver the camera path cannot be tested |
| Have the long lead parts in hand or promised in writing. The list is in [bom/README.md](../bom/README.md) | all | Some parts showed 36 to 70 weeks in the excerpts |
| Get the flash image of the I210 and one MAC address per board | RK-NET | U1 does not work without them |
| Check stock and life cycle of every order code. The three parts below come first | all | Many codes of small parts follow the coding rule of the maker and were not seen in a shop |

Parts to look up first (all from search excerpts of December 2026):

| Part | Where | What was found | What to do |
|---|---|---|---|
| CL32B475KCVZW6E, 4.7 µF 100 V X7R 1210 | RK-PWR, C12 to C15 and C40 to C43 | One shop lists it as obsolete, others as in stock, one as active with 61 weeks | If it is gone, take the second source Murata GRM32DC72A475KE01L (X7S). At most 2.8 mm high. No part with less than 100 V |
| GRM155D71A475ME15J, 4.7 µF 10 V X7T 0402 | RK-CAR, C55, C56, C218, C245, C376 | J at the end is the reel of 40,000 pieces. Out of stock at one shop | GRM155D71A475ME15D is the same part on a small reel |
| 06033W106MAT2A, 10 µF 25 V X6S 0603 | RK-CAM4, C1, C17, C18, C61, C62 | 32 weeks at one shop | Order early. The replacement in rk-cam4/DESIGN.md is an X5R part for 85 °C, good enough for the bench |

The last letter of a Murata code (D, J and others) only names the reel or the bag. The part is the same, so the assembler may change that letter without asking.

## Files to send

For each board, from its `fab` folder:

| File | To |
|---|---|
| `rk-*-gerbers.zip`: copper, mask, paste, print, outline, drill, drill maps, job file. The order notes are inside | Board maker and assembler |
| `rk-*-order-notes.txt`, also as text in the order | Board maker and assembler |
| `rk-*-bom.csv` | Assembler |
| `rk-*-placement.csv` | Assembler |
| The assembly picture `rk-*-top.jpg` and `rk-*-bottom.jpg` and the schematic PDF | Assembler, on request |

Do not send the KiCad files as the order data. [fab_check.py](tests/fab_check.py) has compared the zip files with the board files, and they agree for all five boards. Run it again if a board file changes.

## Form for the bare board

| | RK-CAR rev A | RK-NET rev A | RK-PWR rev B | RK-CAM4 rev A | RK-NAV rev A |
|---|---|---|---|---|---|
| Size mm | 180 x 100 | 64 x 150 | 160 x 90 | 75 x 60 | 60 x 60 |
| Layers | 10 | 6 | 4 | 4 | 4 |
| Thickness mm, 10 % | 1.69 | 1.6 | 1.6 | 1.6 | 1.6 |
| Material | FR-4, Tg 150 °C or more | the same | the same | the same | the same |
| Copper, outer | 35 µm | 35 µm | **70 µm** | 35 µm | 35 µm |
| Copper, inner | 18 µm on all eight | 15 µm (half ounce) | **70 µm** | 35 µm | 15 µm (half ounce) |
| Finish | ENIG | ENIG | ENIG | ENIG | ENIG |
| Mask, print | black, white | green, white | green, white | black, white | green, white |
| Smallest track mm | 0.10 | 0.10 | 0.16 | 0.125 | 0.15 |
| Smallest gap mm | 0.10 | 0.13 | 0.17 in the data, 0.16 allowed | 0.125 | 0.15 |
| Smallest drill mm | 0.20 | 0.20 | 0.20 | 0.35 | 0.25 |
| Smallest via ring mm | 0.125 | 0.125 | 0.10 | 0.125 | 0.125 |
| Depth to drill | 8.5 | 7.8 | 8.0 | 4.6 | 6.4 |
| Vias filled and capped, IPC-4761 type VII | 3285 of 0.20 mm. The 33 of 0.30 mm may be done as well | 1082 of 0.25, 10 of 0.30 and 12 of 0.20 mm | 138 of 0.20, 66 of 0.30 and 6 of 0.33 mm | 376 of 0.35 mm | 366 of 0.25 mm |
| Other vias | none | none | 1624 of 0.25, 0.30 and 0.35 mm, covered with mask | none | none |
| Controlled impedance | yes | yes | **no** | yes | yes |
| Bare gold areas | none | none | none | none | four strips along the edges |
| Class | IPC-6012 class 2 | class 2 | class 2, plating in the holes class 3 | class 2 | class 2 |
| Test | electrical test of every board | the same | the same | the same | the same |
| Papers | stackup, impedance report, cut through a filled via | the same | copper thickness on all layers | stackup, impedance report, cut through a filled via | stackup, impedance report, cut through a filled via |

Notes on the table:

- The job files give sizes that are 0.05 to 0.1 mm larger, because they add the width of the outline. The sizes above are the finished boards.
- The material is our choice (assumed). The class comes from the [test plan](../docs/manufacturing-and-test.md). The layer order and the dielectrics are in the job file of each board.
- RK-CAM4: 32 of the 0.35 mm holes sit in the solder pads of U7 (14), J6 (8), U9 (5), J1 (4) and U4 (1). Upstream leaves them open. The holes under U7 can take more solder than the paste leaves there, so all holes are filled and capped in one step.

### Impedance table

The maker may change the width of these tracks to reach the target with his own material. No other track may move. "Calculated" is the value of the drawn width, from [signal_integrity.py](tests/signal_integrity.py).

| Board | Layer and reference | Kind | Track, gap mm | Target, 10 % | Calculated |
|---|---|---|---|---|---|
| RK-CAR | F over In1, B over In8 | pair | 0.19, 0.18 | 85 ohm | 88.9 |
| RK-CAR | In5 and In7 between their planes | pair | 0.15, 0.125 | 85 ohm | 81.8 |
| RK-CAR | F over In1, B over In8 | pair | 0.17, 0.18 | 90 ohm | 93.5 |
| RK-CAR | In2 and In7 between their planes | pair | 0.125, 0.10 | 90 ohm | 82.8 |
| RK-NET | F over In1, B over In4 | pair | 0.12, 0.17 | 100 ohm | 98.8 to 99.6 |
| RK-NET | F over In1, B over In4 | pair | 0.17, 0.15 | 85 ohm | 83.2 to 83.9 |
| RK-CAM4 | F over In1 | single | 0.187 to 0.20 | 50 ohm | 47.9 at 0.20 mm |
| RK-CAM4 | F over In1, B over In2 | pair | 0.155, 0.125 | 90 ohm | 86.2 to 87.9 |
| RK-NAV | F over In1, ground at the side in 0.25 mm | single | 0.38, allowed 0.30 to 0.42 | 50 ohm | 45.6 |

### Panel

All five boards need a frame. Parts stand close to the edges, and the bottom sides of three boards have no fiducials.

| Board | Fiducials on the board, top and bottom | Frame |
|---|---|---|
| RK-CAR | 4 and 4 | 5 mm rails and tooling holes |
| RK-NET | 3 and 0 | Rails, tooling holes, three fiducials on both sides |
| RK-PWR | 3 and 0 | the same. No slot under the connectors at the edges |
| RK-CAM4 | 0 and 0 | 5 mm frame, tooling holes, three fiducials on both sides |
| RK-NAV | 3 and 0, no parts for the machine on the bottom | Rails and tooling holes. Pads end 0.3 mm from the edge |

Break the boards out of routed tabs. No V-cut on any board.

## Form for the assembly

| | RK-CAR | RK-NET | RK-PWR | RK-CAM4 | RK-NAV |
|---|---|---|---|---|---|
| Sides with parts | 2 | 2, the bottom first | 2, the bottom first | 2 | 1, then J1 to J3 by hand from below |
| Fitted parts, BOM lines in the file | 904, 185 | 316, 83 | 489, 190 | 184, 49 | 112, 53 |
| Column that counts in the BOM | `Fitted RK1` | `Fitted` | `Fitted` | `Fitted` | `Fitted` |
| Stencil | 0.127 mm or thicker at J18 and J1 | 0.127 mm or thicker at J1. 25 windows under U2, do not join them | 0.10 to 0.12 mm (assumed) | 0.10 to 0.12 mm (assumed) | 0.10 to 0.12 mm (assumed) |
| X-ray, every board of the first lot | J1, J18, U8, U11, U12, U13, U75, U21 | J1, U1, U2, U3 to U6, U10 to U14, U29 | Q1 to Q3, Q19, Q4 to Q11, U3, U4, U13, J1, J101 | U7, U9 | U4, U7, U3 |
| Programmed before soldering | none | **U7** | none | none | none |
| Programmed on the bench | U29 through J4 (firmware of U30, still an open item). The module over the recovery USB-C, J3 | the switch settings over I2C, by software at each start | U33 through J13 | none | U6 through J4 |
| Leave empty | all lines with `no`, also J8 | all lines with `no` | all lines with `no`, also J6, J7 and C301 | all lines with `no` | - |
| Lines in the placement file that are no part | FD1 to FD8 | FID1 to FID3, H5 | FID1 to FID3 | none | FID1 to FID3 |

- **Stencil.** The 0.127 mm come from a search excerpt of the connector maker (0.005 inch or more). RK-CAR and RK-NET also have pins with 0.4 mm pitch. If the assembler wants thinner paste there, he can use a stencil with two thicknesses.
- **U7 on RK-NET** is the flash of the network controller. It needs the image and one MAC address of its own for each board. Without it the controller does not start.
- **RK-CAR J8** stays empty, the kit does not use it. J4 and J20 are bare pads for a cable and are not in the lists.
- **RK-PWR, no wave.** Solder the through-hole pins of J2 to J5, J8 to J11, J14 and JP1 by hand or with a selective machine. Parts on the bottom side stand as close as 0.4 mm to these pins.
- **RK-CAR has large connectors on both sides**: J1 on top and J18 on the bottom. The assembler decides which side comes first and if the first one needs glue.
- **RK-NAV U4** is sensitive to moisture (MSL 3). Use no-clean paste, do not wash the board and do not coat it.
- **Lead-free solder** on all boards. J18 of RK-CAR must be the lead-free part ASP-184330-01.
- Many assemblers turn some packages by 90 or 180 degrees. Check pin 1 of every chip, diode and connector in their preview before you release the order.

## What the board maker must confirm in writing

All boards:

1. Every point of the order notes, one by one.
2. The stackup he will use, with material name, dielectric thickness and finished copper of each layer.
3. No change of a track, hole or plane without asking, apart from the widths in the impedance table.
4. The electrical test uses the netlist in the gerber attributes.

RK-CAR:

5. Drill tool 0.20 mm for 3285 holes in a 1.69 mm board, filled with resin and capped with copper. 1059 of them open into solder pads.
6. **0.17 mm from the wall of the 0.20 mm holes to other copper on the inner layers.** Many makers want 0.20 mm. The order stands or falls with this point.
7. 0.29 mm from hole wall to hole wall, 0.30 mm from copper to the board edge at the four module holes.
8. All eight inner layers with 18 µm, In6 as well.

RK-PWR:

9. **0.16 mm track and gap on 70 µm copper, on the inner layer In2 too.** Some makers want 0.20 mm. If the answer is no, take another maker. Thinner copper is not a way out.
10. Ring of 0.10 mm at 90 vias.
11. Which holes are filled (T1, T4 and T5) and which are not.
12. No impedance control.

RK-NET:

13. All vias filled and capped. The holes for pins and screws stay open.
14. 100 ohm and 85 ohm on the outer layers, with report.

RK-NAV:

15. All vias filled and capped. 93 of them open into pads, some only 0.25 mm wide.
16. The two antenna tracks tuned to 50 ohm between 0.30 and 0.42 mm width.
17. The four strips along the edges stay free of mask.

RK-CAM4:

18. 50 ohm and 90 ohm on the outer layers, with report.
19. The ground planes end 0.125 mm from the edge. Cutting them back to 0.2 mm is allowed.
20. All 376 vias filled and capped, 32 of them open into solder pads.
21. Finish ENIG.

## What the assembler must confirm in writing

1. Thickness of the stencil at J1 and J18 of RK-CAR and J1 of RK-NET, and that the 560 openings of each FMC+ connector are cut. They are drawn as circles, so some viewers do not count them.
2. X-ray pictures of the parts in the table, sent with the boards.
3. U7 of RK-NET programmed before soldering, one MAC address per board, and the address on a label.
4. No replacement of a part without a written question. This holds above all for the capacitors of RK-PWR and of the input of RK-CAR, where voltage and material matter. Only the reel letter of a Murata code may differ.
5. How he handles the connectors with 560 and 699 contacts: stock, storage, reflow profile and which side is soldered first.
6. How many extra pieces he needs of each small part.
7. How he solders the through-hole connectors of RK-PWR. No wave.

## When the boards arrive

1. Compare the revision on the print with this page: RK-PWR must say revision B.
2. Look at the X-ray pictures of J1 and J18 before any power.
3. Read the impedance report and the thickness of the board.
4. On RK-PWR and RK-CAM4, check the plugs against the [table of connections](tests/connections.yaml): J5 and J8 of RK-PWR, J1 of RK-CAM4.
5. Then start with section "Bring-up" of the board document. The first steps have no power on the board.
