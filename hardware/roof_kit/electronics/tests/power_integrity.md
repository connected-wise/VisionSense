# Power copper check

This page holds the results of [power_integrity.py](power_integrity.py). The script reads the finished board files, turns the copper of every supply net into a resistor grid and solves the direct current in it. Nothing here was measured, because no board has been built. All numbers are calculated unless the text says otherwise. They belong to the corrected boards after the [hardware audit](../../docs/hardware-audit.md): revision B of rk-pwr, 0.20 mm holes in rk-car, extra vias in rk-net.

## Result

| Board | Highest current | Worst voltage drop in the copper | Hottest copper from its own loss | Order it, as far as the power copper goes? |
|---|---|---|---|---|
| rk-pwr | 33.6 A from the battery | 33 mV from J1 to the converters and 10 mV back, 0.5 % of 9.5 V | 10 K above the air | Yes |
| rk-car | 11 A at 23.5 V, 8.2 A to the module | 141 mV on 12 V (1.2 %), 45 mV on 1.8 V (2.5 %, at the V_ADJ output for rk-net), 23 mV on the module supply (0.15 %) | 8 K above the air | Yes for the T4000. The T5000 is limited by U11, not by the copper |
| rk-cam4 | 1.7 A | 28 mV on 12 V (0.2 %) | 1.4 K above the air | Yes |
| rk-net | 1.4 A in the core supply | 6 mV before the inductor, 3 mV after it (0.3 %) | 0.4 K above the air | Yes |

No supply net has a break, a missing connection or a neck that gets too hot. No pin of the module connector is above its rating in normal use.

## What the audit changed, and what stays

1. **rk-pwr, battery current (PI-1), corrected.** The sense taps of R201 sat in the copper beside the pads. The reading was 4 % high. In revision B they leave from the inner corners of the pads. Now it is 0.1 % high, and the firmware can use the 0.750 mΩ of the parts list. Each board still needs a calibration.
2. **rk-pwr and rk-net, single vias (PI-3), corrected.** Every sensor and fan output that changes the layer now does it through two vias, and so does the switch node of the core converter U5 on rk-net. One bad via no longer takes a sensor out.
3. **rk-pwr, tightest copper (PI-4), text corrected.** The copper is unchanged. See [The tight spots of rk-pwr](#the-tight-spots-of-rk-pwr).
4. **Pod temperature report (PI-2), open.** The copper loss is not in the board losses of [board-temperatures.md](../../mechanical/pod/board-temperatures.md): 2.1 W on rk-pwr at 9.5 V and 300 W, and at most 1.7 W on rk-car. That page names it now, but its temperatures are still without it.
5. **T5000, open.** If the current limit of U11 is 20 % low, the 330 W peak pulls the module supply to 13.8 V, and to 13.1 V if the three 1000 µF capacitors are 20 % low too. Power good falls at 14.31 V. Better copper does not help. Do the load step of the bring-up, step 7 of section 14 of the [rk-car file](../rk-car/DESIGN.md), on every T5000 board.

## How to run it

```
export PI_KICAD_PYTHON="python3"                    # a Python that can import pcbnew of KiCad 10
export PI_CACHE=/some/folder                        # results are kept here, never in the repository
python power_integrity.py --check                   # solver against known answers
python power_integrity.py --run rk-pwr              # also rk-car, rk-cam4, rk-net. A text behind it picks single paths
python power_integrity.py --heat rk-pwr             # needs --run first
python power_integrity.py --sense
python power_integrity.py --sweep
python power_integrity.py --decoupling
python power_integrity.py --spice rk-pwr            # also rk-car. Needs ngspice
python power_integrity.py --spice-copper
python power_integrity.py --figures                 # needs --heat for rk-pwr and rk-car first
python power_integrity.py --report                  # writes the tables between the markers of this page
```

Times on two busy cores: rk-pwr 27 s, rk-car 99 s, the small boards 12 and 16 s, `--heat` 2 to 11 s for each board, `--sense` 34 s, the sweep 39 s, the pictures 36 s. The SPICE cases take 3.5 minutes for rk-pwr, 1 minute for rk-car and 55 s with the board copper. The whole page takes about 10 minutes.

## Method

- Tracks, arcs, pads, vias and filled zones come from KiCad's own geometry of the .kicad_pcb file. The copper thickness comes from the stackup in the same file: 70 µm on all layers of rk-pwr, 35 µm outside and 18 µm inside on rk-car, 35 µm on all layers of rk-cam4, 35 µm outside and 15 µm inside on rk-net.
- Every layer is a grid of square cells, 0.05 to 0.3 mm wide. The strip between two cell centres conducts with the share of its area that is copper, so narrow and slanted copper is not lost between cells.
- A via is a resistor from layer to layer. Wall thickness: 25 µm on rk-pwr, 20 µm on the others, assumed.
- A pad is one solid piece of metal. All pads of one terminal of a part have the same voltage. Connector pins hang on their own contact resistance: 30 mΩ for the module connector (highest value in the maker's data, search excerpt), 20 mΩ for J18 and the drive socket and 5 mΩ for the 23.5 V connector (both assumed).
- Copper is at 85 °C, 26 % above its resistance at 20 °C.
- Currents are the highest continuous ones of the design files. rk-pwr: 300 W on the bus with 9.5 V at the board. rk-car: T5000 with 130 W on SYS_VIN_HV and 6 A on SYS_VIN_MV, and every converter at the highest load of its table at the same time. A real kit stays below this.
- Pulsed currents in the converters use their rms value.

**Temperature rise, two estimates.**

- *Alone in free air.* IPC-2221: I = k ΔT^0.44 A^0.725 with k = 0.048 outside and 0.024 inside, A in square mil. It describes a long, straight track with no other copper near it. Our necks are 0.5 to 10 mm long between wide copper, so this number is far too high for them. It is good for ranking.
- *With the board around it.* Heat conduction in the real copper of all nets, in the laminate (0.8 W/mK along, 0.3 W/mK across) and in all vias, with 10 W/m²K to still air on both sides (assumed). It contains the copper loss only. The heat of the parts comes on top and is much larger, see [board-temperatures.md](../../mechanical/pod/board-temperatures.md).
- *Via.* The heat in the barrel leaves through both ends: ΔT = I²ρL²/(8kS²), L board thickness, S copper cross section of the wall, k = 385 W/mK. It holds as long as both ends sit in copper pours. It gives the middle of the barrel above its pads.

## Check of the solver

The last nine rows compare with [check_copper.py](../rk-pwr/check_copper.py), an older program with its own parser and a coarser grid.

<!-- check -->
| Case | This solver | Expected | Difference | Limit |
|---|---|---|---|---|
| track 40 x 1.0 mm, 35 um, 0 degrees | 24.886 mohm | 24.736 mohm | +0.6 % | 4.0 % |
| track 40 x 1.0 mm, 35 um, 30 degrees | 25.284 mohm | 24.736 mohm | +2.2 % | 4.0 % |
| track 40 x 1.0 mm, 35 um, 45 degrees | 25.491 mohm | 24.736 mohm | +3.1 % | 4.0 % |
| track 40 x 0.25 mm, 35 um, 0 degrees | 98.694 mohm | 98.944 mohm | -0.3 % | 8.0 % |
| track 40 x 0.25 mm, 35 um, 30 degrees | 105.977 mohm | 98.944 mohm | +7.1 % | 8.0 % |
| track 40 x 0.25 mm, 35 um, 45 degrees | 100.989 mohm | 98.944 mohm | +2.1 % | 8.0 % |
| ten vias 0.3 mm in parallel between two solid pads | 143.761 uohm | 143.761 uohm | +0.0 % | 0.1 % |
| ring of eight vias, current of the busiest one at 8 A | 1.024 A | 1.000 A | +2.4 % | 3.0 % |
| disc, contact radius 2 mm to rim radius 20 mm | 0.228 mohm | 0.227 mohm | +0.6 % | 2.0 % |
| heat: 1 W spread over a 100 x 10 mm board | 50.000 K | 50.000 K | -0.0 % | 0.1 % |
| heat: 1 W into the end of the same board (fin) | 133.569 K | 134.453 K | -0.7 % | 2.0 % |
| rk-pwr Q4 to L2, on all the time: this solver against check_copper.py | 4.913 mV | 5.262 mV | -6.6 % | 15.0 % |
| rk-pwr L2 to Q6, charge: this solver against check_copper.py | 1.979 mV | 1.767 mV | +12.0 % | 15.0 % |
| rk-pwr L2 to Q7, deliver: this solver against check_copper.py | 8.240 mV | 7.451 mV | +10.6 % | 15.0 % |
| rk-pwr Q6 to R202, charge: this solver against check_copper.py | 5.137 mV | 4.641 mV | +10.7 % | 15.0 % |
| rk-pwr Q1, Q2 to Q3: this solver against check_copper.py | 10.277 mV | 9.880 mV | +4.0 % | 10.0 % |
| rk-pwr R201 to L1: this solver against check_copper.py | 3.564 mV | 3.272 mV | +8.9 % | 15.0 % |
| rk-pwr L1 to both phases: this solver against check_copper.py | 14.057 mV | 14.757 mV | -4.7 % | 10.0 % |
| rk-pwr Q19 to J2: this solver against check_copper.py | 9.864 mV | 9.705 mV | +1.6 % | 10.0 % |
| rk-pwr Shunts back to J101: this solver against check_copper.py | 10.905 mV | 10.037 mV | +8.6 % | 10.0 % |
<!-- end check -->

Thin tracks at 30 degrees come out up to 7 % too high. This is on the safe side. The two programs agree within 12 %. check_copper.py now counts the one transistor that conducts, so the rows of the switch nodes can be compared too.

## rk-pwr

Coordinates are board coordinates in mm.

<!-- rk-pwr -->
| Path | A | Worst drop, mV | Part of the rail | Loss, W | Most loaded copper | Alone in free air (IPC-2221), K | Busiest via | Middle of the barrel, K |
|---|---|---|---|---|---|---|---|---|
| Battery stud to Q1, Q2 | 33.6 | 2.4 at Q2 | 0.03 % | 0.073 | 49 A/mm², F.Cu (147, 44), neck 26.0 mm with 33.7 A | 6 | 0.36 A, 0.30 mm (147, 45) | 0.0 |
| Battery stud to Q1 alone (the FETs share badly) | 33.6 | 2.2 at Q2 | 0.02 % | 0.070 | 50 A/mm², F.Cu (147, 44), neck 26.0 mm with 33.7 A | 6 | 0.33 A, 0.30 mm (147, 45) | 0.0 |
| Q1, Q2 to Q3 | 33.6 | 10.6 at Q2 | 0.11 % | 0.264 | 88 A/mm², F.Cu (127, 47), neck 7.0 mm with 20.5 A | 17 | 1.59 A, 0.30 mm (123, 49) | 0.1 |
| Q3 to R201 | 33.6 | 1.8 at R201 | 0.02 % | 0.062 | 78 A/mm², F.Cu (110, 49), neck 8.9 mm with 32.5 A | 33 | no via in the path | - |
| R201 to L1, protected battery | 33.6 | 3.7 at L1 | 0.04 % | 0.124 | 88 A/mm², F.Cu (102, 49), neck 12.5 mm with 33.6 A | 20 | no via in the path | - |
| L1 to both phases | 33.6 | 14.5 at Q4 | 0.15 % | 0.460 | 64 A/mm², F.Cu (91, 46), neck 10.1 mm with 23.0 A | 12 | 1.66 A, 0.30 mm (90, 54) | 0.1 |
| Phase A, switch node 1, Q4 to L2 | 16.3 | 5.1 at Q4 | 0.05 % | 0.083 | 76 A/mm², F.Cu (86, 25), neck 4.7 mm with 16.5 A | 20 | no via in the path | - |
| Phase A, switch node 2, L2 to Q6 (rms) | 12.7 | 2.0 at Q6 | 0.02 % | 0.026 | 43 A/mm², F.Cu (70, 27), neck 10.2 mm with 12.7 A | 3 | no via in the path | - |
| Phase A, switch node 2, L2 to Q7 (rms) | 10.2 | 8.5 at Q7 | 0.09 % | 0.087 | 146 A/mm², F.Cu (65, 24), neck 0.5 mm with 5.9 A | 83 | no via in the path | - |
| Phase A, Q6 to R202 (rms) | 12.7 | 5.3 at Q6 | 0.06 % | 0.068 | 118 A/mm², F.Cu (73, 19), neck 1.5 mm with 12.9 A | 75 | no via in the path | - |
| Phase A, Q7 to R204 | 6.4 | 1.6 at Q7 | 0.01 % | 0.010 | 28 A/mm², F.Cu (54, 17), neck 16.4 mm with 6.4 A | 0 | no via in the path | - |
| Phase A, ripple current into C24 and C25 (rms) | 7.9 | 2.5 at C24 | 0.01 % | 0.019 | 26 A/mm², F.Cu (61, 23), neck 8.7 mm with 7.2 A | 1 | no via in the path | - |
| Phase B, switch node 1, Q8 to L3 | 16.3 | 5.1 at Q8 | 0.05 % | 0.083 | 76 A/mm², F.Cu (86, 69), neck 4.7 mm with 16.5 A | 20 | no via in the path | - |
| Phase B, switch node 2, L3 to Q10 (rms) | 12.7 | 2.0 at Q10 | 0.02 % | 0.026 | 42 A/mm², F.Cu (70, 71), neck 10.2 mm with 12.7 A | 3 | no via in the path | - |
| Phase B, switch node 2, L3 to Q11 (rms) | 10.2 | 8.4 at Q11 | 0.09 % | 0.085 | 146 A/mm², F.Cu (67, 71), neck 0.5 mm with 4.9 A | 62 | no via in the path | - |
| Phase B, Q10 to R203 (rms) | 12.7 | 4.4 at Q10 | 0.05 % | 0.056 | 89 A/mm², F.Cu (73, 63), neck 2.2 mm with 12.8 A | 38 | no via in the path | - |
| Phase B, Q11 to R205 | 6.4 | 1.6 at Q11 | 0.01 % | 0.010 | 28 A/mm², F.Cu (54, 61), neck 16.4 mm with 6.4 A | 0 | no via in the path | - |
| Phase B, ripple current into C52 and C53 (rms) | 7.9 | 2.5 at C52 | 0.01 % | 0.019 | 26 A/mm², F.Cu (61, 68), neck 8.9 mm with 7.1 A | 1 | no via in the path | - |
| Bus at 300 W, 11 A to the carrier | 12.8 | 5.7 at U13 | 0.02 % | 0.059 | 24 A/mm², F.Cu (42, 35), neck 5.5 mm with 7.2 A | 2 | 0.76 A, 0.30 mm (18, 28) | 0.0 |
| Bus with every sensor output at its limit | 14.1 | 18.1 at U21 | 0.08 % | 0.142 | 67 A/mm², In2.Cu (29, 60), neck 0.4 mm with 2.1 A | 51 | 1.70 A, 0.30 mm (29, 66) | 0.1 |
| Carrier output, R206 to Q19 | 11.0 | 1.7 at Q19 | 0.01 % | 0.019 | 66 A/mm², F.Cu (38, 28), neck 5.2 mm with 11.3 A | 7 | no via in the path | - |
| Carrier output, Q19 to J2 | 11.0 | 28.9 at J2 | 0.12 % | 0.318 | 35 A/mm², B.Cu (25, 19), neck 2.9 mm with 6.4 A | 5 | 1.07 A, 0.30 mm (22, 30) | 0.0 |
| Carrier output in the 1 ms peak of a T5000 (1 ms or limit case) | 16.3 | 42.9 at J2 | 0.18 % | 0.698 | 52 A/mm², B.Cu (25, 19), neck 2.9 mm with 9.5 A | not valid for 1 ms | 1.58 A, 0.30 mm (22, 30) | 0.1 |
| 12 V converter to L5 | 5.0 | 1.4 at L5 | 0.01 % | 0.007 | 44 A/mm², F.Cu (12, 30), neck 1.7 mm with 5.2 A | 8 | no via in the path | - |
| 12 V bus, L5 to the camera switches | 5.0 | 12.5 at U27 | 0.10 % | 0.050 | 71 A/mm², F.Cu (8, 24), neck 0.9 mm with 5.2 A | 21 | no via in the path | - |
| Camera A output | 2.6 | 1.6 at J3 | 0.01 % | 0.004 | 32 A/mm², F.Cu (11, 13), neck 0.9 mm with 2.1 A | 3 | 0.63 A, 0.35 mm (8, 14) | 0.0 |
| Camera B output | 2.6 | 1.0 at J4 | 0.01 % | 0.003 | 22 A/mm², F.Cu (18, 13), neck 1.9 mm with 2.7 A | 1 | no via in the path | - |
| Lidar A output | 2.1 | 13.3 at J5 | 0.06 % | 0.029 | 90 A/mm², B.Cu (13, 78), neck 0.2 mm with 2.1 A | 23 | 1.37 A, 0.35 mm (15, 74) | 0.0 |
| Radar 0 output | 1.1 | 2.4 at J8 | 0.01 % | 0.003 | 27 A/mm², B.Cu (18, 63), neck 0.6 mm with 1.2 A | 2 | 0.59 A, 0.35 mm (18, 64) | 0.0 |
| Radar 1 output | 1.1 | 4.2 at J8 | 0.02 % | 0.005 | 31 A/mm², B.Cu (16, 60), neck 0.6 mm with 1.2 A | 2 | 0.63 A, 0.35 mm (19, 57) | 0.0 |
| Radar 2 output | 1.1 | 13.7 at J8 | 0.06 % | 0.015 | 62 A/mm², In2.Cu (13, 56), neck 0.2 mm with 1.1 A | 25 | 0.72 A, 0.35 mm (15, 48) | 0.0 |
| Radar 3 output | 1.1 | 17.9 at J8 | 0.08 % | 0.019 | 62 A/mm², F.Cu (25, 58), neck 0.2 mm with 1.2 A | 7 | no via in the path | - |
| Radar 4 output | 1.1 | 17.4 at J8 | 0.07 % | 0.019 | 61 A/mm², B.Cu (22, 51), neck 0.2 mm with 1.2 A | 7 | 0.69 A, 0.35 mm (30, 51) | 0.0 |
| Fan 1 output | 1.1 | 6.6 at J9 | 0.03 % | 0.007 | 46 A/mm², F.Cu (35, 78), neck 0.2 mm with 1.1 A | 5 | no via in the path | - |
| Fan 2 output | 1.1 | 6.2 at J10 | 0.03 % | 0.007 | 43 A/mm², B.Cu (42, 78), neck 0.2 mm with 1.1 A | 5 | 0.58 A, 0.35 mm (43, 77) | 0.0 |
| Ground return at 300 W, all loads | 33.6 | 25.5 at J2 | 0.27 % | 0.466 | 28 A/mm², F.Cu (77, 26), neck 6.5 mm with 10.8 A | 4 | 1.22 A, 0.30 mm (78, 27) | 0.0 |
| Ground return, carrier peak of a T5000 (1 ms or limit case) | 44.3 | 41.6 at J2 | 0.44 % | 1.026 | 37 A/mm², F.Cu (77, 26), neck 6.5 mm with 14.5 A | not valid for 1 ms | 1.64 A, 0.30 mm (78, 27) | 0.1 |
<!-- end rk-pwr -->

<!-- rk-pwr-pins -->
| Path | Connector | Pins | Mean, A | Highest | Lowest |
|---|---|---|---|---|---|
| Carrier output, Q19 to J2 | J2 | 3 | 3.667 | 3.747 A in 1 | 3.601 A in 3 |
| Carrier output in the 1 ms peak of a T5000 | J2 | 3 | 5.433 | 5.553 A in 1 | 5.336 A in 3 |
| Ground return at 300 W, all loads | J2 | 3 | 3.000 | 3.041 A in 6 | 2.967 A in 4 |
| Ground return, carrier peak of a T5000 | J2 | 3 | 5.433 | 5.504 A in 6 | 5.377 A in 4 |
<!-- end rk-pwr-pins -->

With six wires the 23.5 V connector J2 carries 3.7 A per pin, 5.6 A for 1 ms. The harness of the pod has only four wires there (contacts 1, 3, 4 and 6), which makes 5.5 A and 8.3 A. The tables above were calculated with six. Distributor pages give up to 9 A per pin for 2 or 3 circuits (search excerpt). The value for 6 circuits was not found, it is lower.

![Current density on F.Cu of rk-pwr](figures/pi_rk-pwr_power_path.png)

### The tight spots of rk-pwr

![Current density in phase A](figures/pi_rk-pwr_phase_a.png)

- **Source of Q7 and Q11.** The gate resistor R16 (R32 in phase B) stands in the pour of switch node 2, and the gate pad blocks the rest. The inductor current (16.3 A while Q7 is on, 10.2 A rms) reaches the source pads in only two ways: through 0.42 mm of copper beside the gate pad and through 0.45 mm at the other end of the resistor. The table shows 146 A/mm² rms in the first one, as a mean over about 0.5 mm.
- **Source of Q6 to the shunt R202.** The neck is 1.5 mm wide and carries 12.7 A rms, 118 A/mm². Phase B has 2.2 mm.

IPC-2221 alone would give 60 to 80 K. The necks are only about 1 mm long and sit between large pads, so they are about 1 K hotter than the copper around them in the board model. The whole path from the inductor to Q7 loses 0.09 W per phase, so wider copper cannot save more than that. Revision B kept these spots, because R16 and R32 would have needed a new route for the gate lines. Look at them with a thermal camera in the first test at full load.

## rk-car

<!-- rk-car -->
| Path | A | Worst drop, mV | Part of the rail | Loss, W | Most loaded copper | Alone in free air (IPC-2221), K | Busiest via | Middle of the barrel, K |
|---|---|---|---|---|---|---|---|---|
| J2 to Q32, Q33 | 11.0 | 27.7 at Q33 | 0.12 % | 0.302 | 65 A/mm², F.Cu (162, 13), neck 4.0 mm with 4.7 A | 5 | no via in the path | - |
| Q32, Q33 to Q41, Q42 | 11.0 | 4.0 at Q41 | 0.02 % | 0.029 | 71 A/mm², F.Cu (154, 15), neck 5.9 mm with 5.7 A | 4 | 0.19 A, 0.20 mm (154, 15) | 0.0 |
| VCC to all converters | 10.9 | 93.5 at U75 | 0.40 % | 0.479 | 90 A/mm², F.Cu (118, 35), neck 2.0 mm with 5.9 A | 25 | 0.48 A, 0.20 mm (148, 16) | 0.0 |
| Module supply, U11 to L3 | 8.2 | 5.4 at L3 | 0.03 % | 0.044 | 122 A/mm², F.Cu (121, 40), neck 2.2 mm with 8.2 A | 44 | no via in the path | - |
| Module supply, L3 to R65 | 8.2 | 6.3 at R65 | 0.04 % | 0.051 | 44 A/mm², F.Cu (105, 43), neck 6.2 mm with 5.7 A | 4 | no via in the path | - |
| Module supply, R65 to J1, T5000 at 130 W | 8.2 | 23.2 at J1 | 0.15 % | 0.190 | 76 A/mm², F.Cu (101, 42), neck 3.3 mm with 5.8 A | 10 | 1.52 A, 0.20 mm (85, 23) | 0.2 |
| Module supply, T5000 at 130 W, contacts without resistance (1 ms or limit case) | 8.2 | 12.5 at J1 | 0.08 % | 0.103 | 76 A/mm², F.Cu (101, 42), neck 3.2 mm with 6.1 A | not valid for 1 ms | 1.85 A, 0.20 mm (87, 27) | 0.3 |
| Module supply, R65 to J1, T4000 at 90 W | 5.7 | 16.0 at J1 | 0.10 % | 0.091 | 52 A/mm², F.Cu (101, 42), neck 3.3 mm with 4.0 A | 4 | 1.05 A, 0.20 mm (85, 23) | 0.1 |
| Module supply, T5000 330 W for 1 ms, start of the step (1 ms or limit case) | 20.8 | 100.5 at J1 | 0.63 % | 1.749 | 130 A/mm², In4.Cu (103, 51), neck 10.6 mm with 10.0 A | not valid for 1 ms | 4.07 A, 0.20 mm (85, 23) | 1.5 |
| Module supply, T4000 200 W for 1 ms, start of the step (1 ms or limit case) | 12.6 | 58.2 at J1 | 0.37 % | 0.602 | 71 A/mm², In4.Cu (103, 51), neck 10.7 mm with 5.5 A | not valid for 1 ms | 2.46 A, 0.20 mm (85, 23) | 0.5 |
| Always-on 5 V, U75 to L8 | 6.0 | 3.8 at L8 | 0.08 % | 0.023 | 77 A/mm², F.Cu (64, 9), neck 2.5 mm with 6.0 A | 18 | no via in the path | - |
| Always-on 5 V, L8 to R366 | 6.0 | 10.4 at R366 | 0.21 % | 0.062 | 86 A/mm², F.Cu (56, 4), neck 2.1 mm with 6.0 A | 24 | no via in the path | - |
| Always-on 5 V, R366 to Q9 | 6.3 | 18.4 at U79 | 0.37 % | 0.029 | 105 A/mm², F.Cu (51, 7), neck 1.5 mm with 6.2 A | 44 | no via in the path | - |
| Always-on 5 V, Q9 to R76 | 6.0 | 2.7 at R76 | 0.05 % | 0.016 | 117 A/mm², F.Cu (56, 9), neck 1.4 mm with 6.1 A | 47 | no via in the path | - |
| SYS_VIN_MV, R76 to J1 | 6.0 | 26.4 at J1 | 0.53 % | 0.159 | 107 A/mm², F.Cu (55, 11), neck 1.8 mm with 6.2 A | 32 | no via in the path | - |
| 5 V, U12 to L1 | 6.4 | 3.3 at L1 | 0.07 % | 0.021 | 66 A/mm², F.Cu (121, 61), neck 3.2 mm with 6.4 A | 14 | no via in the path | - |
| 5 V, L1 to R77 | 6.4 | 1.9 at R77 | 0.04 % | 0.012 | 48 A/mm², F.Cu (115, 63), neck 6.7 mm with 4.3 A | 2 | no via in the path | - |
| 5 V to all switches | 6.4 | 29.9 at U40 | 0.60 % | 0.145 | 63 A/mm², F.Cu (110, 63), neck 3.5 mm with 4.6 A | 6 | 0.51 A, 0.20 mm (110, 62) | 0.0 |
| 3.3 V, U13 to L2 | 6.0 | 2.7 at L2 | 0.08 % | 0.016 | 67 A/mm², F.Cu (121, 78), neck 3.0 mm with 6.0 A | 14 | no via in the path | - |
| 3.3 V, L2 to R258 | 6.0 | 3.3 at R258 | 0.10 % | 0.020 | 50 A/mm², F.Cu (113, 78), neck 3.6 mm with 6.1 A | 10 | no via in the path | - |
| 3.3 V to all loads | 6.0 | 19.9 at U45 | 0.60 % | 0.067 | 59 A/mm², B.Cu (65, 41), neck 1.6 mm with 3.0 A | 8 | 0.48 A, 0.20 mm (64, 40) | 0.0 |
| NVMe drive, R213 to J13 | 3.0 | 9.1 at J13 | 0.27 % | 0.027 | 28 A/mm², B.Cu (63, 44), neck 2.6 mm with 2.2 A | 2 | no via in the path | - |
| 12 V, U8 to L6 | 2.0 | 0.8 at L6 | 0.01 % | 0.002 | 31 A/mm², F.Cu (122, 92), neck 2.3 mm with 2.0 A | 2 | no via in the path | - |
| 12 V, L6 to R22 | 2.0 | 1.7 at R22 | 0.01 % | 0.003 | 18 A/mm², F.Cu (112, 95), neck 3.5 mm with 1.0 A | 0 | no via in the path | - |
| 12 V to R247 | 2.0 | 140.5 at R247 | 1.17 % | 0.281 | 63 A/mm², F.Cu (75, 97), neck 1.0 mm with 2.0 A | 7 | 0.58 A, 0.20 mm (25, 88) | 0.0 |
| 12 V to J18, RK-NET | 2.0 | 15.0 at J18 | 0.12 % | 0.030 | 49 A/mm², B.Cu (22, 87), neck 1.0 mm with 2.0 A | 6 | no via in the path | - |
| 1.8 V, U7 to L7 | 1.4 | 1.0 at L7 | 0.06 % | 0.001 | 42 A/mm², F.Cu (85, 76), neck 0.6 mm with 1.4 A | 7 | no via in the path | - |
| 1.8 V, L7 to R10 | 1.4 | 3.3 at R10 | 0.19 % | 0.005 | 45 A/mm², F.Cu (88, 76), neck 0.5 mm with 1.4 A | 9 | no via in the path | - |
| 1.8 V to V_ADJ of RK-NET | 1.4 | 45.1 at U49 | 2.51 % | 0.012 | 34 A/mm², F.Cu (87, 70), neck 0.5 mm with 1.2 A | 6 | 0.42 A, 0.20 mm (87, 70) | 0.0 |
| 1.15 V to the hub | 1.0 | 4.1 at U21 | 0.35 % | 0.004 | 41 A/mm², In4.Cu (136, 71), neck 0.5 mm with 0.4 A | 9 | 0.54 A, 0.20 mm (135, 70) | 0.0 |
| Ground return, T5000, every rail at its highest load | 10.7 | 27.0 at J13 | 0.11 % | 0.320 | 19 A/mm², In8.Cu (162, 4), neck 24.0 mm with 1.1 A | 0 | 1.08 A, 0.20 mm (161, 4) | 0.1 |
<!-- end rk-car -->

<!-- rk-car-pins -->
| Path | Connector | Pins | Mean, A | Highest | Lowest |
|---|---|---|---|---|---|
| J2 to Q32, Q33 | J2 | 3 | 3.667 | 3.757 A in 3 | 3.596 A in 1 |
| Module supply, R65 to J1, T5000 at 130 W | J1 | 39 | 0.210 | 0.395 A in B63 | 0.064 A in B3 |
| Module supply, T5000 at 130 W, contacts without resistance | J1 | 39 | 0.210 | 2.170 A in D65 | 0.000 A in B3 |
| Module supply, R65 to J1, T4000 at 90 W | J1 | 39 | 0.145 | 0.273 A in B63 | 0.044 A in B3 |
| Module supply, T5000 330 W for 1 ms, start of the step | J1 | 39 | 0.533 | 0.992 A in B63 | 0.164 A in B3 |
| Module supply, T4000 200 W for 1 ms, start of the step | J1 | 39 | 0.323 | 0.601 A in B63 | 0.099 A in B3 |
| SYS_VIN_MV, R76 to J1 | J1 | 10 | 0.600 | 0.634 A in L30 | 0.563 A in L39 |
| NVMe drive, R213 to J13 | J13 | 9 | 0.333 | 0.416 A in 2 | 0.229 A in 74 |
| 12 V to J18, RK-NET | J18 | 5 | 0.400 | 0.443 A in C37 | 0.359 A in L36 |
| Ground return, T5000, every rail at its highest load | J2 | 3 | 3.583 | 3.599 A in 6 | 3.573 A in 5 |
| Ground return, T5000, every rail at its highest load | J1 | 247 | 0.058 | 0.105 A in L63 | 0.040 A in A21 |
| Ground return, T5000, every rail at its highest load | J13 | 16 | 0.188 | 0.207 A in MP2 | 0.166 A in 1 |
| Ground return, T5000, every rail at its highest load | J18 | 239 | 0.011 | 0.026 A in Y40 | 0.005 A in Y01 |
<!-- end rk-car-pins -->

![Current density in the module supply](figures/pi_rk-car_module_supply.png)

The module connector is rated 1.0 A per contact. The maker also gives 0.75 A for a board with 35 µm copper and 1.2 A for 70 µm (search excerpts). In normal use the busiest pin of SYS_VIN_HV has 0.40 A and the busiest pin of SYS_VIN_MV has 0.63 A. The 1 ms peak of a T5000 gives 0.99 A in one pin. The ground pins have 0.1 A or less each.

The current is not shared evenly. The 20 pins near R65 carry 6.7 A and the 19 pins on the far side 1.5 A. The far group is about 60 mm away and gets its current only through In4, a strip 13 to 15 mm wide in 18 µm copper. The upstream board has the same copper on F.Cu and In4. rk-car adds copper on B.Cu for the three capacitors.

### What the result depends on

T5000 at 130 W, SYS_VIN_HV from R65 to J1.

<!-- sweep -->
| Change | Drop, mV | Busiest pin of J1 | Busiest via | Middle of the barrel, K |
|---|---|---|---|---|
| as in the table: contact 30 mΩ, hole 0.20 mm, 20 µm copper | 23.2 | B63, 0.40 A | 1.52 A at (85, 23) | 0.2 |
| contact 15 mΩ | 18.5 | B63, 0.47 A | 1.67 A at (85, 23) | 0.3 |
| contact 5 mΩ | 15.0 | B63, 0.63 A | 1.73 A at (85, 23) | 0.3 |
| hole 0.20 mm, 10 µm copper | 23.9 | B63, 0.40 A | 1.32 A at (85, 23) | 0.6 |
| hole 0.10 mm as in the board before the audit | 24.0 | B63, 0.40 A | 1.27 A at (85, 23) | 0.6 |
| the two busiest vias open | 27.3 | B63, 0.38 A | 0.51 A at (101, 42) | 0.0 |
<!-- end sweep -->

Better contacts share worse. With contacts of 5 mΩ or more the busiest pin stays below 0.75 A. Contacts without any resistance would put 2.2 A into pin D65, which is a limit case and not a real connector. The true contact resistance is not known, only its highest value. A thin wall in the 0.20 mm holes or a missing via does not make the module supply fail.

## rk-cam4

<!-- rk-cam4 -->
| Path | A | Worst drop, mV | Part of the rail | Loss, W | Most loaded copper | Alone in free air (IPC-2221), K | Busiest via | Middle of the barrel, K |
|---|---|---|---|---|---|---|---|---|
| J1 to the fuse | 1.7 | 0.7 at F1 | 0.01 % | 0.001 | 17 A/mm², F.Cu (59, 11), neck 2.7 mm with 1.7 A | 1 | no via in the path | - |
| Fuse to Q2 | 1.7 | 0.6 at Q2 | 0.01 % | 0.001 | 23 A/mm², F.Cu (57, 16), neck 2.3 mm with 1.7 A | 1 | no via in the path | - |
| 12 V to U9 and the converters | 1.7 | 27.8 at U9 | 0.23 % | 0.046 | 29 A/mm², In2.Cu (21, 26), neck 1.7 mm with 1.7 A | 9 | 0.38 A, 0.35 mm (3, 34) | 0.0 |
| Camera A, U9 to L1 | 0.4 | 5.5 at L1 | 0.05 % | 0.002 | 14 A/mm², B.Cu (5, 28), neck 0.8 mm with 0.4 A | 0 | 0.39 A, 0.35 mm (6, 38) | 0.0 |
| Camera A, L13 to J2 | 0.4 | 10.5 at J2 | 0.09 % | 0.004 | 56 A/mm², F.Cu (14, 6), neck 0.2 mm with 0.4 A | 2 | no via in the path | - |
| Camera B, U9 to L2 | 0.4 | 8.5 at L2 | 0.07 % | 0.003 | 37 A/mm², F.Cu (7, 32), neck 0.3 mm with 0.4 A | 1 | 0.39 A, 0.35 mm (18, 27) | 0.0 |
| Camera B, L14 to J3 | 0.4 | 10.5 at J3 | 0.09 % | 0.004 | 56 A/mm², F.Cu (25, 6), neck 0.2 mm with 0.4 A | 2 | no via in the path | - |
| Camera C, U9 to L3 | 0.4 | 15.1 at L3 | 0.13 % | 0.006 | 19 A/mm², B.Cu (29, 27), neck 0.6 mm with 0.4 A | 0 | 0.39 A, 0.35 mm (29, 27) | 0.0 |
| Camera C, L15 to J4 | 0.4 | 10.5 at J4 | 0.09 % | 0.004 | 56 A/mm², F.Cu (37, 6), neck 0.2 mm with 0.4 A | 2 | no via in the path | - |
| Camera D, U9 to L4 | 0.4 | 15.6 at L4 | 0.13 % | 0.006 | 20 A/mm², F.Cu (8, 33), neck 0.3 mm with 0.4 A | 1 | 0.39 A, 0.35 mm (8, 32) | 0.0 |
| Camera D, L16 to J5 | 0.4 | 10.5 at J5 | 0.09 % | 0.004 | 56 A/mm², F.Cu (48, 6), neck 0.2 mm with 0.4 A | 2 | no via in the path | - |
| Ground return | 1.7 | 0.9 at J2 | 0.01 % | 0.001 | 7 A/mm², F.Cu (62, 10), neck 0.6 mm with 0.0 A | 0 | 0.34 A, 0.35 mm (60, 10) | 0.0 |
<!-- end rk-cam4 -->

Each camera supply runs through one or two single vias.

## rk-net

<!-- rk-net -->
| Path | A | Worst drop, mV | Part of the rail | Loss, W | Most loaded copper | Alone in free air (IPC-2221), K | Busiest via | Middle of the barrel, K |
|---|---|---|---|---|---|---|---|---|
| 12 V from J1 to the converters and the fuse | 0.9 | 11.7 at U3 | 0.10 % | 0.007 | 16 A/mm², In2.Cu (59, 11), neck 1.3 mm with 0.3 A | 1 | 0.31 A, 0.30 mm (59, 12) | 0.0 |
| 12 V to RK-NAV | 0.3 | 7.6 at J7 | 0.06 % | 0.002 | 32 A/mm², In2.Cu (18, 78), neck 0.6 mm with 0.3 A | 3 | 0.29 A, 0.30 mm (19, 77) | 0.0 |
| 3.3 V, U3 to L1 | 1.0 | 0.4 at L1 | 0.01 % | 0.000 | 14 A/mm², F.Cu (54, 12), neck 2.3 mm with 1.0 A | 0 | no via in the path | - |
| 3.3 V to all loads | 1.0 | 2.8 at U6 | 0.08 % | 0.002 | 7 A/mm², In3.Cu (49, 15), neck 50.0 mm with 1.0 A | 0 | 0.20 A, 0.25 mm (25, 64) | 0.0 |
| 5 V to the CAN transceivers | 0.4 | 2.4 at U13 | 0.05 % | 0.001 | 11 A/mm², In2.Cu (10, 23), neck 0.8 mm with 0.1 A | 0 | 0.07 A, 0.25 mm (11, 52) | 0.0 |
| Core 1.2 V, U5 to L3 | 1.4 | 6.4 at L3 | 0.54 % | 0.009 | 75 A/mm², F.Cu (41, 64), neck 0.4 mm with 1.5 A | 13 | 0.86 A, 0.30 mm (39, 63) | 0.0 |
| Core 1.2 V to U2 and the beads | 1.4 | 3.1 at U2 | 0.26 % | 0.003 | 13 A/mm², In2.Cu (39, 68), neck 6.5 mm with 0.9 A | 1 | 0.37 A, 0.25 mm (37, 67) | 0.0 |
| Analog 1.2 V to U2 | 0.5 | 1.6 at U2 | 0.13 % | 0.001 | 13 A/mm², In3.Cu (39, 69), neck 3.5 mm with 0.5 A | 1 | 0.19 A, 0.25 mm (39, 68) | 0.0 |
| 2.5 V to U2 | 0.4 | 7.8 at U2 | 0.31 % | 0.003 | 38 A/mm², F.Cu (22, 65), neck 0.3 mm with 0.4 A | 1 | 0.40 A, 0.25 mm (23, 68) | 0.0 |
| Ground return | 0.7 | 0.8 at U2 | 0.01 % | 0.002 | 4 A/mm², In1.Cu (45, 66), neck 34.0 mm with 0.4 A | 0 | 0.10 A, 0.25 mm (46, 69) | 0.0 |
<!-- end rk-net -->

<!-- rk-net-pins -->
| Path | Connector | Pins | Mean, A | Highest | Lowest |
|---|---|---|---|---|---|
| 12 V from J1 to the converters and the fuse | J1 | 5 | 0.185 | 0.189 A in L40 | 0.180 A in L36 |
| Ground return | J1 | 241 | 0.003 | 0.010 A in M40 | 0.000 A in C05 |
<!-- end rk-net-pins -->

The switch node of the core converter U5 changes the layer twice. Each change now has two 0.3 mm vias. The busier one carries 0.86 A, before the audit a single one had 1.4 A.

## Temperature rise from the copper loss

<!-- heat -->
| Board | Copper loss, W | Mean rise, K | Highest rise, K | Where |
|---|---|---|---|---|
| rk-pwr | 2.11 | 7.3 | 10.2 | F.Cu (102, 50) |
| rk-car | 1.73 | 4.8 | 7.5 | F.Cu (121, 39) |
| rk-cam4 | 0.08 | 0.9 | 1.4 | F.Cu (14, 10) |
| rk-net | 0.02 | 0.1 | 0.4 | F.Cu (41, 64) |
<!-- end heat -->

The loss grows with the square of the current. The battery fuse is 40 A for the T4000 kit and 50 A for the T5000 kit. At 50 A the battery path of rk-pwr has 2.2 times the loss of the table. Scaled from the 10 K above, this is at most about 22 K. It was not solved on its own.

![Temperature rise](figures/pi_temperature_rise.png)

## Current sense taps

The copper between the end of a shunt and its tap adds to the shunt voltage.

<!-- sense -->
| Shunt | Reads | A | Shunt voltage, mV | Added by copper, mV | Reads too high by |
|---|---|---|---|---|---|
| rk-pwr R201 | battery current limit and monitor | 33.6 | 25.2 | +0.027 | +0.1 % |
| rk-pwr R204 | average current loop, phase A | 6.4 | 38.1 | +0.074 | +0.2 % |
| rk-pwr R205 | average current loop, phase B | 6.4 | 38.1 | +0.083 | +0.2 % |
| rk-pwr R204 | phase current monitor A | 6.4 | 38.1 | +1.065 | +2.8 % |
| rk-pwr R205 | phase current monitor B | 6.4 | 38.1 | +1.393 | +3.7 % |
| rk-pwr R206 | carrier output switch | 9.0 | 18.0 | +0.176 | +1.0 % |
| rk-car R65 | module supply monitor | 8.2 | 8.2 | +0.003 | +0.0 % |
| rk-car R366 | always-on 5 V monitor | 6.0 | 6.0 | +0.000 | +0.0 % |
| rk-car R77 | 5 V monitor | 6.4 | 6.4 | +0.000 | +0.0 % |
| rk-car R258 | 3.3 V monitor | 6.0 | 6.0 | +0.002 | +0.0 % |
<!-- end sense -->

The pads of the shunt are taken as solid metal, so the true error can be different. How much is not known, which is why each board needs a calibration. Copper changes by 0.39 % per kelvin, so the added part drifts, but a drift of 40 K changes the reading by less than 1 %. The two phases share the current through R24, R25, R40 and R41, and these taps are good. The phase monitors U5 and U6 read 2.8 and 3.7 % high. The circuit that shares the current uses them too. It sees the difference of 0.9 %, which moves about 0.06 A from phase B to phase A at full load.

## Decoupling

The allowed impedance is the allowed dip divided by the load step. For SYS_VIN_HV the step is from the module data (330 W for 1 ms, and 22 A at 20 V for less than 6 µs, search excerpts), and the dip ends where power good falls. For the other rails half of the highest current and 2.5 % or 5 % are assumed, because we have no published figure.

Capacitors as fitted (counted in the netlists), with what is left at their voltage and at the low end of the tolerance. The shares are assumed for the size and type: 20 % for 22 µF 25 V 0805 at 15.9 V, 55 % for the same part at 5 V, 35 % for 22 µF 0603 at 5 V, 25 % for 10 µF 0402 at 5 V, 75 % for 22 µF at 1.2 V, 80 % for the 1000 µF hybrids. Each capacitor has 1.0 to 1.2 nH with its pads and vias, the hybrids 6 nH. A regulator is an inductance that meets the capacitance at its assumed bandwidth of 30 to 100 kHz.

<!-- decoupling -->
| Rail | Step | Allowed dip | Target | Capacitance left | Highest impedance below 1 MHz | Same, half the capacitance left | Same, a third of the bandwidth |
|---|---|---|---|---|---|---|---|
| SYS_VIN_HV, T5000 | 12.60 A (130 W to 330 W, power good falls at 14.31 V) | 1590 mV | 126 mΩ | 2476 µF | 6.1 mΩ at 465 kHz | 7.4 mΩ | 8.2 mΩ |
| SYS_VIN_HV, T5000, 440 W | 19.50 A (130 W to 440 W for less than 6 us) | 1590 mV | 82 mΩ | 2476 µF | 6.1 mΩ at 465 kHz | 7.4 mΩ | 8.2 mΩ |
| SYS_VIN_MV | 3.00 A (half of 6 A, 5 % of 5 V, both assumed) | 250 mV | 83 mΩ | 130 µF | 20.5 mΩ at 48 kHz | 37.6 mΩ | 54.8 mΩ |
| RK-NET +1V2 core | 0.45 A (half of the 0.90 A core current, 2.5 % of 1.2 V, both assumed) | 30 mV | 67 mΩ | 66 µF | 19.0 mΩ at 92 kHz | 35.8 mΩ | 52.6 mΩ |
| RK-CAM4 1.2 V | 0.15 A (step of 0.15 A and 2.5 % of 1.2 V, both assumed) | 30 mV | 200 mΩ | 30 µF | 43.4 mΩ at 91 kHz | 80.0 mΩ | 116.6 mΩ |
| RK-CAR 1.15 V hub core | 0.50 A (half of 1.0 A and 2.5 % of 1.15 V, both assumed) | 29 mV | 58 mΩ | 54 µF | 27.8 mΩ at 86 kHz | 48.6 mΩ | 69.3 mΩ (over) |
<!-- end decoupling -->

![Impedance of the supplies](figures/pi_impedance.png)

With the assumed values every rail is below its limit by a factor of 2 or more. With half the capacitance all of them still are, the hub core of rk-car with only 16 % to spare. With a third of the regulator bandwidth the hub core goes over its limit. Its limit is itself an assumption, so this is a point to measure on the first board and not a fault. Limits of this model:

- It is for small signals. U11 can deliver about 19.5 A, and a T5000 asks for 20.8 A in the 1 ms peak. The peak therefore depends on the current limit and the charge in the three hybrids. The SPICE cases below cover that, this table does not.
- Above about 1 MHz the planes, the pins of the module and its own capacitors decide. The table only covers the board.
- The capacitance left at voltage and the bandwidth of the regulators are assumed. The last two columns show how far the answer depends on them.

## SPICE cases of rk-pwr and rk-car, run again

The scripts in [rk-pwr/sim](../rk-pwr/sim) and [rk-car/sim](../rk-car/sim) were run in a copy with ngspice. Every number in the stored result files was compared with the new run.

<!-- spice -->
| Script | Values compared | Largest difference | Built-in checks | Time, s |
|---|---|---|---|---|
| rk-pwr/sim/run_sims.py | 1261 | 0.000 % | 58 pass, 0 fail | 207 |
| rk-car/sim/peak_load.py | 437 | 0.000 % | none in the script | 7 |
| rk-car/sim/start_chain.py | 303 | 0.000 % | none in the script | 53 |
<!-- end spice -->

### rk-pwr

Behaviour models of the parts. They check the design equations, not the silicon. The four rows on the cable loop belong to finding PWR-1: at 9.5 V and 300 W the converter starts to swing against the inductance of the battery cable from 5 µH. The limit for the loop is therefore 4 µH.

<!-- spice-pwr -->
| Case | Result | Limit in the script | Outcome |
|---|---|---|---|
| Test A, 101 V, 0.5 ohm, 5 ms rise, 400 ms | VPROT 36.7 V, Q1 and Q2 65 V and 95 W for 0.5 ms | below 40 V, 120 V and 1424 W | 392 ms without the bus, as designed |
| Test A, 101 V, 0.5 ohm, 10 ms rise, 400 ms | VPROT 36.7 V, Q1 and Q2 66 V and 57 W for 0.5 ms | below 40 V, 120 V and 1358 W | 555 ms without the bus, as designed |
| Test A, 79 V, 4 ohm, 10 ms rise, 40 ms, kit at 60 W | VPROT 36.5 V, Q1 and Q2 43 V and 28 W for 0.3 ms | below 40 V, 120 V and 1684 W | 22 ms without the bus, as designed |
| Test A, 101 V, 5 ms, with the U36 cut disabled (single fault) | VPROT 36.5 V, Q1 and Q2 93 V and 431 W for 2.6 ms | below 40 V, 120 V and 591 W | 390 ms without the bus, as designed |
| Test B, 35 V clamped at the terminal, 5 ms rise, 400 ms | VPROT 34.5 V, Q1 and Q2 0 V and 2 W for 0.0 ms | below 40 V, 120 V and 3024 W | bus rides through |
| Jump start, 26 V (first 0.5 s of 60 s) | VPROT 25.3 V, Q1 and Q2 0 V and 1 W for 0.0 ms | below 40 V, 120 V and 3024 W | bus rides through |
| Step 4.7 to 11 A, 9.5 V in, matched within 1 % | bus 23.45 V, dip 149 mV, highest 23.58 V, phases 113 mA apart | dip below 4 %, below 24.08 V, below 300 mA | holds |
| Step 4.7 to 11 A, 13.5 V in | bus 23.45 V, dip 111 mV, highest 23.54 V, phases 107 mA apart | dip below 4 %, below 24.08 V, below 300 mA | holds |
| Step 4.7 to 11 A, 26 V in | bus 23.45 V, dip 71 mV, highest 23.50 V, phases 95 mA apart | dip below 4 %, below 24.08 V, below 300 mA | holds |
| Step 4.7 to 11 A, 9.5 V in, references at opposite limits (0.788 and 0.812 V) | bus 23.10 V, dip 147 mV, highest 23.26 V, phases 112 mA apart | dip below 4 %, below 24.08 V, below 300 mA | holds |
| 1 ms peak, T5000, typical | bus 22.9 to 23.60 V, converter input 7.2 V | from 12 V or lower | rides through from 9.5 V battery |
| 1 ms peak, T5000, LM5176 peak limit 100 mV | bus 21.5 to 24.03 V, converter input 7.8 V | from 12 V or lower | rides through from 9.5 V battery |
| 1 ms peak, T5000, peak limit 100 mV, bus capacitors -20 % | bus 21.0 to 24.11 V, converter input 7.8 V | from 12 V or lower | rides through from 9.5 V battery |
| 1 ms peak, T5000, peak limit 100 mV, overvoltage trip 24.08 V | bus 21.5 to 24.03 V, converter input 7.8 V | from 12 V or lower | rides through from 9.5 V battery |
| 1 ms peak, T5000, U1 limit 45 mV | bus 22.9 to 23.62 V, converter input 7.2 V | from 12 V or lower | rides through from 9.5 V battery |
| 1 ms peak, T5000, U1 limit 45 mV, peak limit 140 mV | bus 23.1 to 23.51 V, converter input 8.3 V | from 12 V or lower | rides through from 10.5 V battery |
| 1 ms peak, T5000, EN threshold 1.29 V, EN currents low | bus 22.9 to 23.60 V, converter input 7.2 V | from 12 V or lower | rides through from 9.5 V battery |
| 1 ms peak, T5000, slope ramp lowers the peak limit | bus 20.9 to 24.21 V, converter input 8.3 V | from 12 V or lower | rides through from 9.5 V battery |
| 1 ms peak, T5000, slope ramp lowers a 100 mV limit | bus 19.4 to 24.27 V, converter input 9.1 V | from 12 V or lower | rides through from 9.5 V battery |
| 1 ms peak, T5000, slope ramp lowers a 100 mV limit, overvoltage trip 24.08 V | bus 21.7 to 23.93 V, converter input 10.8 V | from 12 V or lower | rides through from 12 V battery |
| 1 ms peak, T4000, typical | bus 23.3 to 23.48 V, converter input 8.3 V | from 12 V or lower | rides through from 9.5 V battery |
| 1 ms peak, T4000, slope ramp lowers a 100 mV limit, capacitors -20 % | bus 21.9 to 23.93 V, converter input 8.7 V | from 12 V or lower | rides through from 9.5 V battery |
| 1 ms peak, T4000, EN threshold 1.29 V, U1 limit 45 mV | bus 23.3 to 23.48 V, converter input 8.3 V | from 12 V or lower | rides through from 9.5 V battery |
| Loop of the battery cable, 300 W, 9.5 V, 20 mOhm | stable up to 4.5 µH, swings from 5 µH | 4 µH at 300 W | see PWR-1 in the audit |
| Loop of the battery cable, 263 W, 9.5 V, 20 mOhm | stable up to 5 µH, swings from 5.5 µH | 4 µH at 300 W | see PWR-1 in the audit |
| Loop of the battery cable, 300 W, 9.5 V, 35 mOhm | stable up to 6 µH, swings from 6.5 µH | 4 µH at 300 W | see PWR-1 in the audit |
| Loop of the battery cable, 300 W, 13.5 V, 20 mOhm | stable up to 6.5 µH, swings from 7 µH | 4 µH at 300 W | see PWR-1 in the audit |
<!-- end spice-pwr -->

The model takes R201 as 0.75 mΩ and has no board copper. `--spice-copper` takes R201 as 0.752 mΩ and adds 1.3 mΩ of copper in the battery path to four of the cases, among them the two with the least room. No case needs a higher battery voltage than before. The last one only holds from 12 V, which is also the limit of the script, so it has no spare step. It needs all three tolerances at their bad end at once. Below 12 V the bus then falls to about 2.5 V and the computer restarts, so the module stays at 100 W until step 14 of the bring-up of [rk-pwr](../rk-pwr/DESIGN.md) is done.

<!-- spice-copper -->
| Case | Lowest battery voltage, as stored | With the copper of the board |
|---|---|---|
| T5000, typical | 9.5 V | 9.5 V |
| T5000, LM5176 peak limit 100 mV | 9.5 V | 9.5 V |
| T5000, U1 limit 45 mV, peak limit 140 mV | 10.5 V | 10.5 V |
| T5000, slope ramp lowers a 100 mV limit, overvoltage trip 24.08 V | 12 V | 12 V |
<!-- end spice-copper -->

### rk-car

Averaged model of U11 with assumed loop gains. It shows if the charge is enough. It does not show if the real converter is stable with 3 mF.

<!-- spice-car -->
| Case | Result | Limit | Outcome |
|---|---|---|---|
| T4000, 90 to 200 W for 1 ms, U11 limit 19.6 A, 3 x 1 mF at 100 % | lowest 15.81 V, inductor 13.8 A | 14.31 V | holds |
| T4000, 90 to 200 W for 1 ms, U11 limit 19.6 A, 3 x 1 mF at 80 % | lowest 15.81 V, inductor 13.7 A | 14.31 V | holds |
| T4000, 90 to 200 W for 1 ms, U11 limit 15.9 A, 3 x 1 mF at 100 % | lowest 15.81 V, inductor 13.8 A | 14.31 V | holds |
| T4000, 90 to 200 W for 1 ms, U11 limit 15.9 A, 3 x 1 mF at 80 % | lowest 15.81 V, inductor 13.7 A | 14.31 V | holds |
| T5000, 130 to 330 W for 1 ms, U11 limit 19.6 A, 3 x 1 mF at 100 % | lowest 15.22 V, inductor 19.6 A | 14.31 V | holds |
| T5000, 130 to 330 W for 1 ms, U11 limit 19.6 A, 3 x 1 mF at 80 % | lowest 15.03 V, inductor 19.6 A | 14.31 V | holds |
| T5000, 130 to 330 W for 1 ms, U11 limit 15.9 A, 3 x 1 mF at 100 % | lowest 13.80 V, inductor 15.9 A | 14.31 V | power good falls for 421 µs |
| T5000, 130 to 330 W for 1 ms, U11 limit 15.9 A, 3 x 1 mF at 80 % | lowest 13.12 V, inductor 15.9 A | 14.31 V | power good falls for 801 µs |
| Automatic start after a gap of 0 to 30 s | press of 69 to 192 ms, released after at most 649 ms | longer than 60 ms, shorter than 4800 ms | starts in every corner |
<!-- end spice-car -->

## What this check does not cover

- Heat of the parts, contact heating in connectors and lugs, and solder joints.
- High frequency current in the converters. Skin depth at 260 kHz is 0.13 mm, more than the 70 µm copper, but the current of a switching edge follows the shortest loop and not the direct current path.
- Real etching. The tracks are as wide as drawn. A board maker may take 10 to 20 % off narrow tracks in 70 µm copper, and inner foils can be thinner than their nominal value.
- The module itself. Its own copper changes how the pins share the current.
- rk-nav, which is counted with 0.29 A at 12 V, so no net is near 1 A. rk-cab, whose board file is not routed yet and has no filled copper.
- Supplies below 1 A on the four boards, apart from the ones in the tables.
