# Signal and fabrication check

This page holds the results of two scripts that read the finished board files. Nothing here was measured on a board, because no board has been built. All numbers are calculated unless the text says otherwise.

| Script | What it does | Time |
|---|---|---|
| [signal_integrity.py](signal_integrity.py) | Finds the fast nets in the .kicad_pcb files, solves the field of each cross section, checks impedance, skew, loss, vias, planes and neighbours | 4.5 min the first time, 20 s after that |
| [fab_check.py](fab_check.py) | Compares the gerber and drill files with the boards, measures the smallest features, checks BOM and placement lists | 30 to 45 s |

```
python signal_integrity.py            # all boards, writes figures/si_*.png
python signal_integrity.py --solver   # only the check against published formulas
python fab_check.py                   # all boards
```

Both need Python with numpy, scipy, shapely and matplotlib. KiCad is not needed. The versions checked here are the corrected boards after the [hardware audit](../../docs/hardware-audit.md): the files of 25 December 2026, with revision B of rk-pwr.

## Result

| Board | Fast signals | Order it with the present files? |
|---|---|---|
| rk-car | All interfaces in use are inside the limits | Yes, if the maker confirms 0.17 mm from hole wall to inner copper |
| rk-cam4 | Inside the limits | Yes |
| rk-net | Inside the limits | Yes |
| rk-nav | Inside the limits | Yes |
| rk-pwr | No fast signals | Yes, from a maker that accepts 0.16 mm tracks in 70 µm copper |

What goes into the order form, the impedance table and the questions to the maker are in [ordering.md](../ordering.md).

## What the audit found here, and what was done

| Finding | Before | Now |
|---|---|---|
| FAB-1, holes of rk-car | 3285 holes of 0.10 mm through 1.7 mm, open in 940 small solder pads | 0.20 mm in the board and drill file, filled and capped. The depth is 8.5 times the drill, the ring 0.125 mm |
| FAB-2, paste under U2 of rk-net | One opening of 103 mm² | 25 windows of 1.6 mm, 62 % of the pad |
| FAB-3, open vias in pads of rk-nav | 92 small pads with an open hole of 0.25 mm | All vias filled and capped in the board file and the order notes |
| FAB-4, parts without order code | 665 resistors and capacitors on three boards | None on any board |
| FAB-5, narrow tracks of rk-pwr | 0.16 mm in 70 µm copper | Unchanged. The maker must confirm it |
| FAB-6, job files | rk-car without impedance control, rk-cam4 with finish "None" | All right. The job file of rk-pwr no longer asks for impedance control, which that board does not need |
| FAB-7, fiducials | None on rk-cam4, none on the bottom of rk-net and rk-pwr | Unchanged. They go on the panel frame |
| FAB-8, placement list and C30 of rk-car | 134 test points in the list, wrong code at C30 | Test points gone, code of C30 right |
| SI-1, impedance | rk-nav 46 ohm instead of 50.7, camera pairs of rk-car 83 instead of 90 | The tracks are unchanged and inside the tolerance. The texts are corrected, and both boards are ordered with controlled impedance |

## Fast signals

### Method

- The script takes the tracks, vias, pads, filled areas and the stackup from the board file. It follows each net from pad to pad in steps of 0.1 mm.
- At each step it takes track width, gap to the partner, side copper and the planes above and below. It solves the electric field of this cross section with finite volumes on a graded grid.
- Loss includes copper with a roughness of 1.5 µm (assumed) and the loss tangent of the board file, 0.02.
- Solder mask is not in the board files as a material. Assumed: 20 µm on laminate, 12 µm on copper, permittivity 3.5.
- A via is a short line with an open stub. Crosstalk uses the three nearest neighbours of each pair and the distance over the length they run together.
- Sources of the limits: memory of common design guides. They are marked as assumed in the script. No design guide was opened.

The solver was checked against published formulas in 16 cases. The formulas are from memory of the papers.

| Case | Source | Largest difference |
|---|---|---|
| Single track on an outer layer, 3 cases | Hammerstad and Jensen 1980 | 1.0 % |
| Pair on an outer layer, 3 pairs, both modes | Kirschning and Jansen 1984 | 0.8 % |
| Single track and pairs between two planes, 5 values | Cohn, exact | 0.8 % |
| Loss between two planes, copper and dielectric | Pozar, example 3.5 | 2.2 % |

The solver is always a little low, by about 0.7 %. The parser was compared with KiCad's own reading of 10 432 pads on five boards: net, position and size agree.

### Impedance, loss and skew

Z is the mean over the tracks longer than 3 mm. Loss is at the Nyquist frequency for one board, without connectors. Return loss is against the standard's impedance: 100 ohm for CSI and SFI, although the tracks are drawn for 90 and 85 ohm. Service and free ports are not used by the kit when it drives.

| Board, interface | Nyquist | Length mm | Drawn for | Z calculated | Skew in pair, limit | Loss, limit | Return loss | Vias |
|---|---|---|---|---|---|---|---|---|
| rk-cam4, camera coax inputs | 3 GHz | 32 to 39, chip side 4 | 50 | 48 | single line | 0.63 dB, 1.0 | 28 dB | 0 |
| rk-cam4, CSI | 0.75 GHz | 55 to 67 | 90 | 87 to 88 | 1.4 ps, 10 | 0.36 dB, 1.5 | 16 dB | 2 |
| rk-car, CSI | 0.75 GHz | 97 to 112 | 90 | 83 to 86 | 1.6 ps, 10 | 0.96 dB, 1.5 | 15 dB | 2 |
| rk-car, SSD, PCIe Gen 4 x4 | 8 GHz | 14 to 49 | 85 | 84 to 90 | below 0.1 ps, 2 | 1.8 dB, 8 | 15 dB | 1 |
| rk-car, PCIe to rk-net | 1.25 GHz | 63 to 72, clock 138 | 85 | 85 to 94 | 0.2 ps, 20 | 0.62 dB, 3 | 21 dB | 0 to 4 |
| rk-car, SFP+ uplink, 10.3 Gbit/s | 5.16 GHz | 136 to 137 | 85 | 85 to 90 | 0.8 ps, 5 | 3.5 dB, 6 | 14 dB | 2 |
| rk-net, PCIe | 1.25 GHz | 8 to 11 | 85 | 88 to 93 | 2.5 ps, 20 | 0.09 dB, 1 | 36 dB | 0 to 2 |
| rk-net, 1000BASE-T to T5, port 1 | 62.5 MHz | 7 to 22 | 100 | 99 to 100 | 2.7 ps, 50 | 0.02 dB, 0.5 | 50 dB | 0 |
| rk-net, 1000BASE-T, chip side | 62.5 MHz | 23 to 82 | 100 | 99 to 100 | 5.5 ps, 50 | 0.09 dB, 0.5 | 48 dB | 0 |
| rk-net, 1000BASE-T, cable side | 62.5 MHz | 11 to 38 | 100 | 100 to 103 | 26.7 ps, 50 | 0.04 dB, 0.5 | 42 dB | 0 to 2 |
| rk-net, CAN FD and RS-422 | 4 to 5 MHz | 3 to 59 | none | 95 to 110 | below 75 ps | 0.01 dB | not needed | 0 to 3 |
| rk-nav, antenna inputs | 1.575 GHz | 8 | 50 | 46 | single line | 0.04 dB, 0.5 | 31 dB | 0 |
| rk-nav, RS-422 to rk-net | 5 MHz | 14 to 30 | none | 135 to 136 | below 60 ps | 0.01 dB | not needed | 0 to 2 |
| rk-pwr, service CAN | 4 MHz | 21 | none | 119 | 2 ps | 0.01 dB | not needed | 2 |
| rk-car, USB 3.2, service | 5 GHz | 3 to 158 | 90 | 81 to 91 | 0.3 ps, 2 | 5.7 dB, 6 | 12 dB | 0 to 2 |
| rk-car, PCIe C1 and C3, free | 8 GHz | 4 to 80 | 85 | 82 to 90 | 1.7 ps, 2 | 3.5 dB, 8 | 10 dB | 0 to 3 |

No board carries SGMII. Port 1 of the switch on rk-net runs as 1000BASE-T through the transformer T5.

![Mean impedance per interface](figures/si_impedance.png)

![Impedance along five paths](figures/si_path.png)

### Camera ports from board to board

Pin n of J6 on rk-cam4 goes to pin n of J11 or J10 on rk-car through a 50 way flat cable. The script joins the two boards and adds 100 mm of cable (length, loss and delay of the cable are assumed).

- All 20 pairs keep their polarity. The clock pair of each port lands on a clock pair of the module.
- Data lanes arrive between 28 ps before and 4 ps after their clock. One bit at 1.5 Gbit/s lasts 667 ps.
- The loss from the deserializer to the module is 1.5 to 1.7 dB at 0.75 GHz.

### Vias, planes and neighbours

- No fast pair in use runs over a power area or a split of its plane for more than 1 mm, with two exceptions: the SSD clock, and 2.0 mm of the CSI pair CAM1.CSI1_D0 over the 3.3 V area next to J11. The other holes in the planes along the pairs are clearance holes of other vias. The longest without a plane on one side is 2.5 mm, under the SSD clock at (117.9, 74.5) on In5, where In4 has a gap. The other plane, In6, is whole there.
- The vias of rk-car go through the whole board. The longest stub of the SSD pairs is 0.9 mm. It resonates at about 30 GHz, against a signal of 8 GHz.
- The nearest ground via is at most 1.1 mm away for the SSD and the uplink, and 1.5 mm for the CSI pairs on rk-car. Up to a tenth of the wavelength is accepted.
- The highest crosstalk from one neighbour in use is 2.3 %, between the two input pins of one camera port on rk-cam4. The second pin only carries a termination. The SSD lanes reach 1.8 %, the USB service pairs 2.7 %. The limit is 3 %.

### Outside a limit

None of the interfaces in use is outside a limit. Three service or free nets are:

| Net on rk-car | Place | Value |
|---|---|---|
| USBC4_CONN_TX1, service port J5 | (230.5, 128.5), In7 | 3.7 mm at 73 ohm between the pins |
| USBC0_D, debug port J7 | (224.9, 77.9), bottom | 2.0 mm at 72 ohm, and 50 ps skew. No effect at 480 Mbit/s |
| PCIe_{C3x2}.TX0, free slot | connector vias | return loss 9.7 dB, limit 10 dB |

Two notes for the maker's impedance report. The CSI pairs of rk-car come out at 83 ohm, 8 % below the 90 ohm they were drawn for. The antenna tracks of rk-nav come out at 46 ohm. On 8 mm of track this does not matter. A maker who tunes the widths to the target value cures both.

## Fabrication files

### Gerber and drill files against the boards

| Board | Copper layers | Outline mm | Plated holes, file and board | Unplated holes, file and board | Fresh plot |
|---|---|---|---|---|---|
| rk-car | 10 | 180 x 100 | 3369, 3369 | 43, 43 | the same |
| rk-cam4 | 4 | 75 x 60 | 396, 396 | 0, 0 | the same |
| rk-net | 6 | 64 x 150 | 1176, 1176 | 13, 13 | the same |
| rk-nav | 4 | 60 x 60 | 422, 422 | 1, 1 | the same |
| rk-pwr | 4 | 160 x 90 | 1962, 1962 | 21, 21 | the same |

Every track, via, pad and filled area of the board files is in the copper layers of the zip files. All mask, paste, silkscreen, outline, drill and map files are there. The corrected boards were also plotted again with KiCad 10.0.6. The new files equal the ones in the zip files line by line, dates left out:

```
kicad-cli pcb export gerbers -l <copper layers>,F.Mask,B.Mask,F.Paste,B.Paste,F.SilkS,B.SilkS,Edge.Cuts -o DIR/<board>/ <board>.kicad_pcb
kicad-cli pcb export drill --format excellon --excellon-separate-th --generate-map --map-format gerberx2 -o DIR/<board>/ <board>.kicad_pcb
python fab_check.py --replot DIR
```

### Smallest features

In mm. "Usual" is what the makers list without a special process, "special" is listed by some or as an extra.

| Feature | Usual | Special | rk-car | rk-cam4 | rk-net | rk-nav | rk-pwr |
|---|---|---|---|---|---|---|---|
| Track | 0.10, at 70 µm copper 0.20 | 0.09, at 70 µm copper 0.15 | 0.10 | 0.125 | 0.10 | 0.15 | 0.16, special |
| Gap | the same | the same | 0.10 | 0.125 | 0.13 | 0.15 | 0.17, special |
| Drill | 0.20 | 0.15 | 0.20 | 0.35 | 0.20 | 0.25 | 0.20 |
| Ring of a via | 0.125 | 0.05 | 0.125 | 0.125 | 0.125 | 0.125 | 0.10, special |
| Thickness by drill | 8 | 12 | 8.5, special | 4.6 | 7.8 | 6.4 | 8.0 |
| Hole wall to inner copper | 0.20 | 0.15 | 0.17, special | 0.25 | 0.25 | 0.25 | 0.25 |
| Hole wall to hole wall | 0.25 | 0.20 | 0.29 | 0.27 | 0.26 | 0.35 | 0.29 |
| Mask between two pads | 0.10 | 0.07 | 0.126 | 0.198 | 0.15 | 0.15 | 0.196 |
| Copper to the edge | 0.20 | ask | 0.30 | **0.125** | 0.30 | 0.30 | 0.30 |

Nothing is outside what makers list. On rk-pwr 6.1 m of track is 0.16 mm wide in 70 µm copper, 0.91 m of it on the inner layer In2, and 90 vias have 0.50 mm rings around 0.30 mm holes. On rk-cam4 the ground planes come to 0.125 mm of the edge. The maker may cut them back.

Sources of the limits, all from search excerpts, because the pages could not be opened:

- JLCPCB capability pages and blog: via hole 0.20 mm and pad 0.45 mm in one place, 0.15 and 0.25 mm in another. Track and gap 0.09 mm for 4 to 6 layers. Filled and capped vias from 0.15 to 0.55 mm. Inner copper of 70 µm on 4 layers only with one stackup.
- PCBWay capability and tolerance pages: drill from 0.15 mm, aspect ratio 12 on the advanced page, track and gap 0.10 mm. 0.15 mm for 70 µm copper, 0.13 mm at best. Hole to inner copper 0.15 mm.
- Eurocircuits classification of 2019 and design guide: aspect ratio 8, hole to hole 0.25 mm, mask bridge 0.07 mm. The line for 70 µm copper reads 0.200 mm. The excerpt was hard to read.

Ask for the present values before the order.

### Vias in pads, paste, fiducials, edges

| Board | Holes in small solder pads | Paste under the large pads | Fiducials top, bottom | SMD footprints top, bottom | Needs a panel frame |
|---|---|---|---|---|---|
| rk-car | 940 pads, filled and capped | U30 70 to 76 %, U33 38 %, U21 25 % | 4, 4 | 609, 454 | Yes. Pads 0.3 mm from the edge |
| rk-cam4 | 1 pad in U4, filled and capped | U7 43 %, U9 100 %. The large pads of U7, J6, U9 and J1 hold 31 vias of 0.35 mm, filled and capped | **0, 0** | 149, 48 | Yes, with fiducials on the frame |
| rk-net | 6 pads in U21 to U26, 1 in FB1, filled and capped | U2 62 %, others 61 to 63 %, U29 100 % | 3, **0** | 268, 89 | Yes, with fiducials on the bottom |
| rk-nav | 90 pads, filled and capped | right | 3, none needed | 116, 0 | Yes. Pads 0.3 mm from the edge |
| rk-pwr | none | 61 to 72 %, U10 99 % | 3, **0** | 344, 157 | Yes, with fiducials on the bottom |

- The count is of pads up to 2.5 mm² with a hole in them or at their edge, test points left out. The second check in the audit counted 1059 holes in 968 pads on rk-car.
- The board files of rk-car, rk-net, rk-nav and rk-cam4 ask for filling and capping. rk-pwr has it in the order notes only, for the holes in the pads under its chips.
- All vias are covered with solder mask on both sides.
- No part lies outside an outline, apart from connector bodies that stand over the edge on purpose. The script looks at pads only.
- No mask bridge is missing between pads of different nets.
- Silkscreen on pads: the pin 1 mark of U3 on C12 and the text FSYNC on C39 (rk-nav), the text SWD on C164 (rk-pwr). Makers cut the ink away by themselves.
- Test points: rk-car 134, rk-cam4 26, rk-net 18, rk-nav 9, rk-pwr 18. They are bare copper and no part of the order.

### BOM and placement

| Check | rk-car | rk-cam4 | rk-net | rk-nav | rk-pwr |
|---|---|---|---|---|---|
| References in the BOM, fitted | 1078, 904 | 193, 184 | 356, 316 | 112, 112 | 510, 489 |
| Double references, wrong quantities | 0 | 0 | 0 | 0 | 0 |
| Side, rotation or position other than the board | 0 | 0 | 0 | 0 | 0 |
| Fitted parts missing in the placement list | 0 | 0 | 0 | 0 | 0 |
| Placement lines that are no part | FD1 to FD8 | 0 | FID1 to FID3, H5 | FID1 to FID3 | FID1 to FID3 |
| Order code with another chip size than the footprint | 0 | 0 | 0 | 0 | 0 |
| Order code with another value than the BOM | 0 | 0 | 0 | 0 | 0 |
| Fitted parts without an order code | 0 | 0 | 0 | 0 | 0 |

- J8 of rk-car is in the BOM as not fitted. J4 and J20 are bare pads for a cable and are in neither list.
- FD1 to FD8 of rk-car are fiducials. The BOM lists them as fitted, without a code.
- The check finds a missing code. It does not know if a code is right, in stock or still made. Many codes of small parts follow the coding rule of the maker and were not seen in a shop.
- The size check covers chip parts whose order code holds the size. Packages of ICs and connectors against their order codes are not checked here.
- The placement files use the angles and the page origin of KiCad, with y counted downwards as negative numbers. The gerbers use the same origin. Bottom parts have the KiCad angle as seen from the top. Many assemblers turn some packages by 90 or 180 degrees. Check pin 1 of every IC, diode and connector in the assembler's preview.

## Order form and impedance table

Both have moved to [ordering.md](../ordering.md), together with the questions to the maker. The "calculated" column of the impedance table there comes from this check.

## KiCad rule checks

Run again with KiCad 10.0.6 on copies of the corrected boards. "As set" uses the project's own settings. "Strict" switches the ignored rules on and shows the exclusions.

| Board | ERC as set | DRC as set | Strict, what is new |
|---|---|---|---|
| rk-car | 0 errors, 2887 warnings: 1657 symbol library, 1230 footprint link. 17 excluded | 0 errors shown, 199 warnings: footprint library not found. 31 excluded, 5 of them errors | 4 pin errors: open drain outputs tied together and two power flags on one net. 34 four way junctions, 76 tracks off the via centre |
| rk-cam4 | 0 errors, 5 warnings: net names | 0 errors, 5 silkscreen warnings excluded | 3 junctions, 4 footprint filters |
| rk-net | 0, 0 | 0, 0 | 12 footprint filters, 172 tracks off the via centre, 5 silkscreen |
| rk-nav | 0, 0 | 0, 0 | 6 footprint filters, 5 tracks off the via centre, 3 silkscreen |
| rk-pwr | 0, 0 | 0, 0 | 14 footprint filters, 7 tracks off the via centre, 4 silkscreen |

- No board has an unconnected item or a different net between schematic and board. The result is the same after all areas are filled again.
- The strict run also names JP1 of rk-nav and JP2 to JP5 and NT1 to NT6 of rk-pwr: schematic and board disagree if they belong in the BOM. They are solder bridges and net ties, bare copper, and they are not in the BOM.
- The five excluded errors of rk-car are the copper of the mounting holes H5 to H8, 0.30 mm from the edge, and the overlap of J12 and J19. J19 is the cage around the SFP+ connector J12.
- The projects of rk-net, rk-nav and rk-pwr switch these rules off: silkscreen on copper, silkscreen at the edge, silkscreen overlap, text size, missing courtyard and library comparison. So a clean report says nothing about them. The strict run covers them.

## Limits of this check

- The cross sections are two dimensional. Connectors, pads under parts, flat cable and coax jacks are not modelled as fields.
- Loss tangent 0.02 and the roughness are typical values. A maker's laminate can be 30 % better or worse.
- The limits of the interfaces come from memory. The design guide of the module and the data sheets of MAX96724 and I210 were not opened.
- No timing or eye was simulated with models of the chips.
- The nets that come from the original boards were calculated here, but not compared with the original files again.
- Pin assignments, footprints against data sheets and the electrical design are not part of this check.
