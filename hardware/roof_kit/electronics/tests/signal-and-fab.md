# Signal and fabrication check

This page holds the results of two scripts that read the finished board files. Nothing here was measured on a board, because no board has been built. All numbers are calculated unless the text says otherwise.

| Script | What it does | Time |
|---|---|---|
| [signal_integrity.py](signal_integrity.py) | Finds the fast nets in the .kicad_pcb files, solves the field of each cross section, checks impedance, skew, loss, vias, planes and neighbours | About 1 min per run, longer the first time |
| [fab_check.py](fab_check.py) | Compares the gerber and drill files with the boards, measures the smallest features, checks BOM and placement lists | About 1.5 min |

```
python signal_integrity.py            # all boards, writes figures/si_*.png
python signal_integrity.py --solver   # only the check against published formulas
python fab_check.py                   # all boards
```

Both need Python with numpy, scipy, shapely and matplotlib. KiCad is not needed. The versions checked here are the board files of 23 and 25 December 2026.

## Result

| Board | Fast signals | Order it with the present files? |
|---|---|---|
| rk-car | All interfaces in use are inside the limits | No. The drill file asks for 0.10 mm holes through 1.71 mm, and 940 solder pads have an open hole in them. See item 1 |
| rk-cam4 | Inside the limits | Yes, with the notes in the order table |
| rk-net | Inside the limits | Not yet. Change the paste opening of U2 first. See item 2 |
| rk-nav | Inside the limits | Only with filled and capped vias. See item 3 |
| rk-pwr | No fast signals | Yes, from a maker that accepts 0.16 mm tracks in 70 µm copper |

## What to fix before the order

1. **rk-car, 0.10 mm holes and open vias in pads.** The drill file has 3285 plated holes of 0.10 mm in a board of 1.711 mm. That is an aspect ratio of 17. The makers in the table below list 0.15 to 0.20 mm as the smallest drill and 8 to 12 as the highest aspect ratio. This comes from the original Antmicro board. 940 solder pads of small parts, connectors and ICs have a hole in them or at their edge, test points left out. 366 of the 699 pads of the module connector J1 and 321 of the 560 pads of J18 have one. The board file says that no via is filled or capped. An open hole takes solder away from the joint. Order a 0.20 mm drill for all 0.10 mm holes, filled with resin and capped with copper (IPC-4761 type VII). The copper allows it: the ring is then 0.125 mm, the aspect ratio 8.6, and the hole wall keeps at least 0.17 mm to other copper on the inner layers. Better still, change the drill value in the board file and export again, so that nobody has to interpret a note.
2. **rk-net, paste under U2.** The switch U2 has a pad of 10.15 x 10.15 mm under its body. The paste layer opens all of it. 103 mm² of paste lifts the part, and the 0.4 mm pitch leads around it may stay open. [DESIGN.md](../rk-net/DESIGN.md) section 10 asks for windows with about 60 % coverage, but the gerber file does not have them. U1 and U10 to U14 are right, with 61 to 63 %.
3. **rk-nav, open vias in pads.** 92 vias with a 0.25 mm drill lie in or at the edge of small solder pads of 56 parts. Three of them are in the pads of U7 (motion sensor). One such pad gets about 0.01 mm³ of solder, and a finished hole of 0.20 mm has room for 0.05 mm³. The joint can end up empty. Order the vias filled and capped, or move them out of the pads.
4. **rk-car and rk-cam4, order data that is missing.** The job file of rk-car does not say that the impedance is controlled. The files of rk-cam4 give the finish as "None". The order form must say both. The job file of rk-pwr asks for impedance control, which that board does not need.
5. **BOM without order codes.** 665 fitted resistors and capacitors have a value and a size but no order code: 76 on rk-nav, 242 on rk-net and 347 on rk-pwr. FB1 on rk-pwr has none either. An assembler cannot quote these lines without a choice from us.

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
| rk-net, 1000BASE-T to T5, port 1 | 62.5 MHz | 7 to 22 | 100 | 99 to 100 | 2.7 ps, 50 | 0.03 dB, 0.5 | 50 dB | 0 |
| rk-net, 1000BASE-T, chip side | 62.5 MHz | 23 to 82 | 100 | 99 to 100 | 5.5 ps, 50 | 0.12 dB, 0.5 | 48 dB | 0 |
| rk-net, 1000BASE-T, cable side | 62.5 MHz | 11 to 38 | 100 | 100 to 103 | 26.7 ps, 50 | 0.05 dB, 0.5 | 42 dB | 0 to 2 |
| rk-net, CAN FD and RS-422 | 4 to 5 MHz | 3 to 59 | none | 95 to 110 | below 75 ps | 0.01 dB | not needed | 0 to 3 |
| rk-nav, antenna inputs | 1.575 GHz | 8 | 50 | 46 | single line | 0.04 dB, 0.5 | 31 dB | 0 |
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

Two notes for the maker's impedance report. The CSI pairs of rk-car come out at 83 ohm, 8 % below the 90 ohm of the design table. The antenna tracks of rk-nav come out at 46 ohm, not at the 50.7 ohm of [DESIGN.md](../rk-nav/DESIGN.md), because that value leaves out the copper thickness, the solder mask and the ground at the side. On 8 mm of track this does not matter. A maker who tunes the widths to the target value cures both.

## Fabrication files

### Gerber and drill files against the boards

| Board | Copper layers | Outline mm | Plated holes in file, on board | Unplated holes | Fresh plot |
|---|---|---|---|---|---|
| rk-car | 10 | 180 x 100 | 3369, 3369 | 43, 43 | the same |
| rk-cam4 | 4 | 75 x 60 | 396, 396 | 0, 0 | the same |
| rk-net | 6 | 64 x 150 | 1174, 1174 | 13, 13 | the same |
| rk-nav | 4 | 60 x 60 | 422, 422 | 1, 1 | the same |
| rk-pwr | 4 | 160 x 90 | 1924, 1924 | 21, 21 | the same |

Every track, via, pad and filled area of the board files is in the copper layers of the zip files. All mask, paste, silkscreen, outline, drill and map files are there. The boards were also plotted again with KiCad 10.0.6. The new files equal the ones in the zip files line by line, dates left out:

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
| Drill | 0.20 | 0.15 | **0.10, outside** | 0.35 | 0.20 | 0.25 | 0.20 |
| Ring of a via | 0.125 | 0.05 | 0.15, at 0.20 drill 0.125 | 0.125 | 0.125 | 0.125 | 0.10, special |
| Thickness by drill | 8 | 12 | **17.1, outside**, at 0.20 drill 8.6, special | 4.6 | 7.8 | 6.4 | 8.0 |
| Hole wall to inner copper, drill 0.20 or more | 0.20 | 0.15 | 0.17, special | 0.25 | 0.25 | 0.25 | 0.25 |
| Hole wall to hole wall | 0.25 | 0.20 | 0.29 | 0.27 | 0.26 | 0.35 | 0.29 |
| Mask between two pads | 0.10 | 0.07 | 0.126 | 0.198 | 0.15 | 0.15 | 0.196 |
| Copper to the edge | 0.20 | ask | 0.30 | **0.125** | 0.30 | 0.30 | 0.30 |

On rk-pwr 6.0 m of track is 0.16 mm wide in 70 µm copper, 0.84 m of it on the inner layer In2. 90 vias have 0.50 mm rings around 0.30 mm holes.

Sources of the limits, all from search excerpts, because the pages could not be opened:

- JLCPCB capability pages and blog: via hole 0.20 mm and pad 0.45 mm in one place, 0.15 and 0.25 mm in another. Track and gap 0.09 mm for 4 to 6 layers. Filled and capped vias from 0.15 to 0.55 mm. Inner copper of 70 µm on 4 layers only with one stackup.
- PCBWay capability and tolerance pages: drill from 0.15 mm, aspect ratio 12 on the advanced page, track and gap 0.10 mm. 0.15 mm for 70 µm copper, 0.13 mm at best. Hole to inner copper 0.15 mm.
- Eurocircuits classification of 2019 and design guide: aspect ratio 8, hole to hole 0.25 mm, mask bridge 0.07 mm. The line for 70 µm copper reads 0.200 mm. The excerpt was hard to read.

Ask for the present values before the order.

### Vias in pads, paste, fiducials, edges

| Board | Holes in small solder pads | Paste under the large pads | Fiducials top, bottom | SMD footprints top, bottom | Needs a panel frame |
|---|---|---|---|---|---|
| rk-car | 940 pads, mostly 0.10 mm | U30 70 to 76 %, U33 38 %, U21 25 % | 4, 4 | 609, 454 | Yes. Pads 0.3 mm from the edge |
| rk-cam4 | none | U7 43 %, U9 100 % with 5 open vias of 0.35 mm | **0, 0** | 149, 48 | Yes, with fiducials on the frame |
| rk-net | 12 in U21 to U26, 1 in FB1 | **U2 100 %**, others 61 to 63 % | 3, **0** | 268, 89 | Yes, with fiducials on the bottom |
| rk-nav | **92 of 0.25 mm** | right | 3, none needed | 116, 0 | Yes. Pads 0.3 mm from the edge |
| rk-pwr | none | 61 to 72 %, U10 99 % | 3, **0** | 341, 157 | Yes, with fiducials on the bottom |

- All vias are covered with solder mask on both sides. No board file asks for plugging, filling or capping.
- No part lies outside an outline, apart from connector bodies that stand over the edge on purpose. The script looks at pads only.
- No mask bridge is missing between pads of different nets.
- Silkscreen on pads: the pin 1 mark of U3 on C12 and the text FSYNC on C39 (rk-nav), the text SWD on C164 (rk-pwr). Makers cut the ink away by themselves.
- Test points: rk-car 134, rk-cam4 26, rk-net 18, rk-nav 9, rk-pwr 18.

### BOM and placement

| Check | rk-car | rk-cam4 | rk-net | rk-nav | rk-pwr |
|---|---|---|---|---|---|
| References in the BOM, fitted | 1080, 907 | 193, 184 | 356, 316 | 113, 113 | 507, 487 |
| Double references, wrong quantities | 0 | 0 | 0 | 0 | 0 |
| Side, rotation or position other than the board | 0 | 0 | 0 | 0 | 0 |
| Fitted parts missing in the placement list | 0 | 0 | 0 | JP1, a solder bridge | 0 |
| Placement lines that are no part | 134 test points | 0 | FID1 to FID3, H5 | FID1 to FID3 | FID1 to FID3 |
| Order code with another chip size than the footprint | 0 | 0 | 0 | 0 | 0 |
| Order code with another value than the BOM | C30 | 0 | 0 | 0 | 0 |
| Fitted R and C without an order code | 0 | 0 | 242 | 76 | 347 |

- C30 on rk-car has the value 2.2 µF and the order code of a 4.7 µF part, C1608X5R1V475M080AC. The original board has the same slip. The part sits on the 12 V rail VCC, where both values work.
- The size check covers chip parts whose order code holds the size. Packages of ICs and connectors against their order codes are not checked here.
- The placement files use the angles and the page origin of KiCad, with y counted downwards as negative numbers. The gerbers use the same origin. Bottom parts have the KiCad angle as seen from the top. Many assemblers turn some packages by 90 or 180 degrees. Check pin 1 of every IC, diode and connector in the assembler's preview.
- Delete the test points of rk-car from the placement list, or tell the assembler to skip lines without a BOM entry.

## Order form

One line per thing the form or the maker will ask. Thickness tolerance 10 % and IPC class 2 are assumed for all boards.

| | rk-car | rk-cam4 | rk-net | rk-nav | rk-pwr |
|---|---|---|---|---|---|
| Size mm | 180 x 100 | 75 x 60 | 64 x 150 | 60 x 60 | 160 x 90 |
| Layers | 10 | 4 | 6 | 4 | 4 |
| Thickness mm | 1.71 | 1.6 | 1.56 | 1.6 | 1.6 |
| Material | FR-4, Tg 150 °C or more (assumed) | the same | the same | the same | the same |
| Copper outer, inner µm | 35, 18 with In6 35 | 35, 35 | 35, 15 (half ounce) | 35, 15 (half ounce) | 70, 70 |
| Finish | ENIG | ENIG, the file says "None" | ENIG | ENIG | ENIG |
| Mask | Black, both sides | Any colour | Any colour | Any colour | Any colour, tell them 70 µm copper |
| Smallest drill mm | 0.20 in place of 0.10 | 0.35 | 0.20 | 0.25 | 0.20 |
| Vias | All 0.10 mm holes filled and capped, IPC-4761 type VII | Covered with mask | The vias in chip pads filled and capped, others covered | The 0.25 mm vias filled and capped, others covered | Covered, the 138 holes of 0.20 mm in the chip pads filled |
| Impedance control | Yes, table below | Yes, table below | Yes, table below | Yes, one width | No |
| Edge | Routed, no V-cut | Routed, no V-cut. Ground planes come to 0.125 mm of the edge. Allow the maker to cut them back to 0.2 mm | Routed | Routed | Routed |
| Panel | Frame of 5 mm with tooling holes and 3 fiducials on both sides | the same | the same | the same | the same |
| Stencil | Both sides, 0.10 to 0.12 mm (assumed) | the same | the same, windows for U2 | Top only | Both sides |
| Assembly sides | 2 | 2 | 2 | 1, J1 to J3 by hand on the bottom | 2 |
| Test | Electrical test of all nets | the same | the same | the same | the same |
| Report | Impedance coupon, microsection of a filled via | Impedance coupon | Impedance coupon | none | Copper thickness |

Ask the maker of rk-car about In5 and In6. They share one core, with 18 µm copper on one face and 35 µm on the other. If the maker offers only the same foil on both faces, 18 µm on In6 is enough for the signals.

Impedance table to send with the files. "Calculated" is the result of the script with the stackup of the board file.

| Board | Layers, reference | Kind | Track, gap mm | Target | Calculated |
|---|---|---|---|---|---|
| rk-car | F and B, to In1 and In8 | pair | 0.19, 0.18 | 85 ohm +-10 % | 88.9 |
| rk-car | F and B, to In1 and In8 | pair | 0.17, 0.18 | 90 ohm +-10 % | 93.5 |
| rk-car | In5 to In4 and In6, In7 to In6 and In8 | pair | 0.15, 0.125 | 85 ohm +-10 % | 81.8 |
| rk-car | In2 to In1 and In3, In7 to In6 and In8 | pair | 0.125, 0.10 | 90 ohm +-10 % | 82.8 |
| rk-cam4 | F to In1 | single | 0.20 | 50 ohm +-10 % | 47.9 |
| rk-cam4 | F to In1, B to In2 | pair | 0.155, 0.125 | 90 ohm +-10 % | 86.2 to 87.9 |
| rk-net | F to In1, B to In4 | pair | 0.12, 0.17 | 100 ohm +-10 % | 99.6 |
| rk-net | F to In1, B to In4 | pair | 0.17, 0.15 | 85 ohm +-10 % | 83.9 |
| rk-nav | F to In1 | single, ground 0.25 at the side | 0.38 | 50 ohm +-10 % | 45.6 |

The maker may change the track widths to reach the target with his own laminates. The gap to other nets must not fall below the smallest gap of the board.

## KiCad rule checks

Run again with KiCad 10.0.6 on copies of the boards. "As set" uses the project's own settings. "Strict" switches the ignored rules on and shows the exclusions.

| Board | ERC as set | DRC as set | Strict, what is new |
|---|---|---|---|
| rk-car | 0 errors, 3224 warnings: 1994 symbol library, 1230 footprint link. 17 excluded | 0 errors shown, 199 warnings: footprint library not found. 31 excluded, 5 of them errors | 4 pin errors: open drain outputs tied together and two power flags on one net. 34 four way junctions, 76 tracks off the via centre |
| rk-cam4 | 0 errors, 5 warnings: net names | 0 errors, 5 silkscreen warnings | 3 junctions, 4 footprint filters |
| rk-net | 0, 0 | 0, 0 | 12 footprint filters, 172 tracks off the via centre, 5 silkscreen |
| rk-nav | 0, 0 | 0, 0 | 6 footprint filters, 5 tracks off the via centre, 3 silkscreen |
| rk-pwr | 0, 0 | 0, 0 | 14 footprint filters, 9 tracks off the via centre, 4 silkscreen |

- No board has an unconnected item or a difference between schematic and board. The result is the same after all areas are filled again.
- The five excluded errors of rk-car are the copper of the mounting holes H5 to H8, 0.30 mm from the edge, and the overlap of J12 and J19. J19 is the cage around the SFP+ connector J12.
- The projects of rk-net, rk-nav and rk-pwr switch these rules off: silkscreen on copper, silkscreen at the edge, silkscreen overlap, text size, missing courtyard and library comparison. So a clean report says nothing about them. The strict run covers them.

## Limits of this check

- The cross sections are two dimensional. Connectors, pads under parts, flat cable and coax jacks are not modelled as fields.
- Loss tangent 0.02 and the roughness are typical values. A maker's laminate can be 30 % better or worse.
- The limits of the interfaces come from memory. The design guide of the module and the data sheets of MAX96724 and I210 were not opened.
- No timing or eye was simulated with models of the chips.
- The nets that come from the original boards were calculated here, but not compared with the original files again.
- Pin assignments, footprints against data sheets and the electrical design are not part of this check.
