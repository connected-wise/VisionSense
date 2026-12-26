# RK-NAV design

RK-NAV is the position, motion and time board of the RK1 roof kit. It sits in the neck of the pod, in a sealed cup below the lidar plate. It carries a dual antenna GNSS receiver, an IMU, and a microcontroller that turns the GNSS second pulse into the camera trigger.

| Item | Value |
|---|---|
| Revision | A, 2026-12-25. **Never built.** Everything below is calculated, checked by design rules or read from documents |
| Size | 60 x 60 mm, 4 layers, 1.6 mm |
| Mounting | Four M3 holes on a 50 x 50 mm square centred on the board |
| Supply | 12 V nominal, 1.96 W typical, 3.48 W peak (calculated) |
| Parts | 133 including holes, cover strips, test points and fiducials. J1, J2 and J3 are on the underside, everything else is on the top side |
| Shielding | Metal cover, 10 mm high, on a bare ground strip around the top side. The cover is a mechanical part and is not in the BOM of this board |
| Schematic | [rk-nav-schematic.pdf](rk-nav-schematic.pdf) |
| Source | [rk_nav.py](rk_nav.py), stored tracks in [rk-nav.ses](rk-nav.ses), extra checks in [check_rk_nav.py](check_rk_nav.py) |
| Fabrication files | [gerbers](fab/rk-nav-gerbers.zip), [order notes](fab/rk-nav-order-notes.txt), [BOM](fab/rk-nav-bom.csv), [placement](fab/rk-nav-placement.csv) |

![Top side](rk-nav-top.jpg)

![Bottom side](rk-nav-bottom.jpg)

The images show the receiver U4 as bare pads and both inductors as bare pads, because the libraries have no 3D model for them. J1 is shown as an outline for the same reason.

Marks used for the origin of a value:

| Mark | Meaning |
|---|---|
| HM | Septentrio mosaic-G5 Hardware Manual v1.1.1, 28 May 2025, opened and read. The copy is in the SparkFun documentation repository `SparkFun_GNSS_mosaic-G5_P3` |
| RG | Septentrio mosaic-G5 reference guide from the same repository, opened and read |
| LIB | Pin table of the KiCad or Antmicro library symbol |
| EX | Read in a web search excerpt of a datasheet or a distributor page. The full document was not opened |
| MEM | General knowledge. Not looked up |
| CALC | Calculated in [rk_nav.py](rk_nav.py) or [check_rk_nav.py](check_rk_nav.py) |

Check every EX and MEM value against the full datasheet before ordering. Section 14 lists the ones that matter.

## 1. Requirements

| Requirement | Source | Result |
|---|---|---|
| 60 x 60 mm, four M3 holes on 50 x 50 mm | spec.yaml, task | Met, checked by script |
| Dual antenna heading, two SMA connectors, 50 ohm | spec.yaml `gnss_coax` | J2 main, J3 heading. About 46 ohm as drawn (CALC). Ordered as 50 ohm, the board maker tunes the width, see section 5 |
| 12 V in, below 0.3 A | Task | 0.163 A typical, 0.290 A with all peaks added (CALC) |
| J1 pinout | spec.yaml `interfaces.nav` | Met, checked by script |
| 30 Hz camera trigger locked to PPS | spec.yaml `time_sync` | Hardware is there. The [firmware](../../firmware/rk-nav/README.md) does it in simulation and in an emulator, never on a board |
| Ambient -20 to 45 °C at full power, to 55 °C with less | spec.yaml | Main parts rated -40 to 85 °C or wider. Receiver 73 to 75 °C at 45 °C ambient and 78 to 80 °C at 50 °C (CALC), see section 7 |
| Fits the cup in the pod neck, cables leave downwards | [top.py](../../mechanical/pod/top.py) | Met in the CAD with a 10 mm cover and **angled** antenna plugs of 13 mm at most, see section 6 |
| Power in the budget: 1.96 W typical, 3.48 W peak | spec.yaml | Same values (CALC) |

## 2. Block diagram

```mermaid
flowchart LR
  J1["J1 cable to RK-NET"] -- 12 V --> PR["PTC, TVS, diode, LC filter"]
  PR --> BK["U1 TPS62933F<br/>4.0 V"]
  BK --> LD["U2 TLV75533<br/>+3V3D"]
  BK --> LA["U3 TPS7A9101<br/>+3V3A"]
  LA --> G["U4 mosaic-G5 P3H"]
  LA --> I["U7 IIM-42652 IMU"]
  LD --> M["U6 STM32G474CET3"]
  A1["J2 main antenna"] --> G
  A2["J3 heading antenna"] --> G
  G -- "PPS1" --> M
  G -- "2 UARTs" --- M
  I -- "SPI, data ready" --- M
  G -- "PPS1" --> X["U9 mux"]
  M -- "holdover PPS" --> X
  X --> D1["U11 line driver"] -- PPS --> J1
  M -- FSYNC --> D2["U12 line driver"] -- FSYNC --> J1
  M -- "FSYNC, holdover PPS" --> B["U5 buffer"] -- "EVENTA, EVENTB" --> G
  M -- UART --- T["U10 RS-422"] --- J1
```

## 3. Circuit

### 3.1 Power (sheet 1)

**Input.** 12 V enters at J1 pin 1. F1 is a resettable fuse, Littelfuse 1812L110/33MR, 33 V. It holds 1.1 A and trips at 1.95 A at room temperature (EX). It protects this board. The cable is protected by F1 on RK-NET (0.75 A hold), because this fuse sits at the far end of it. D1 (SMAJ15A) clamps surges at 24.4 V. D2 blocks a reversed supply. All parts behind them are rated 30 V or more on the input side. C1, L1, C3 and C4 filter the converter noise.

- Filter corner: 2.2 µH with 10 µF gives 33.9 kHz (CALC). The two 10 µF capacitors are counted at half their value because of the 12 V bias. The converter runs at 1.2 MHz, 35 times higher.
- Damping: the filter impedance is sqrt(2.2 µH / 11 µF) = 0.45 ohm. The resistance of F1 (0.06 to 0.2 ohm, EX), D2, L1 and the cable is in series and damps it. With 0.06 ohm alone the impedance peak is 0.45² / 0.06 = 3.4 ohm (CALC). The converter input looks like -40 ohm at full load, more than ten times higher, so the filter cannot make it unstable.

**Buck converter U1, TPS62933F.** It makes VPRE = 0.8 V x (1 + 40.2k / 10k) = 4.016 V. The F version stays in continuous conduction at light load, so its frequency does not wander into the IMU or GNSS band filters. RT to ground selects 1.2 MHz (EX).

| Quantity | Formula | Result |
|---|---|---|
| VPRE with 1 % reference and 1 % resistors | worst case | 3.913 to 4.122 V |
| Ripple current in L2 | 4.016 x (1 - 4.016 / 11.6) / (3.3 µH x 1.2 MHz) | 0.66 A |
| Ripple voltage on VPRE | 0.66 A / (8 x 1.2 MHz x 30 µF) | 2.3 mV |
| Soft start | 0.8 V x 22 nF / 5.5 µA | 3.2 ms |
| Start threshold at VIN_FLT | 300k and 49.9k divider, EN 1.21 V, 0.7 µA | 8.28 V |
| Stop threshold at VIN_FLT | EN 1.17 V, 2.1 µA | 7.57 V |

**Digital rail U2, TLV75533.** Fixed 3.3 V, 500 mA. It feeds the microcontroller, the line drivers and the logic.

**Low noise rail U3, TPS7A9101.** It makes +3V3A = 0.8 V x (1 + 11.5k / 3.65k) = 3.321 V for the receiver, the antennas and the IMU.

- Worst case 3.238 to 3.405 V. The receiver needs 3.135 to 3.465 V (HM 4.1).
- Worst headroom is 0.51 V. The dropout at 0.56 A was not found in the full datasheet.
- C13 (470 nF) sets a 61 ms soft start and filters the reference. C14 lowers the output noise.
- The microcontroller can switch the rail off (3V3A_EN) and reads the power good output (3V3A_PG). R7 keeps the rail on while the microcontroller is in reset.

A buck converter followed by linear regulators costs 0.28 W at typical load. It keeps switching noise away from the receiver and the IMU.

### 3.2 GNSS receiver (sheet 2)

U4 is a Septentrio mosaic-G5 P3H, order code 410502. Symbol and footprint were drawn from the manual for this board. The SparkFun circuit and footprint were not used.

| Fact | Value used | Source |
|---|---|---|
| Body, pads, pitch | 22.8 x 16.4 mm, 54 edge pads 0.8 x 1.5 mm at 1.2 mm, 40 ground pads 1.1 mm | HM 3.2 drawing |
| Pin numbers and functions | see symbol | HM 4 figure and tables |
| Solder mask opening | 0.05 mm larger than the pad | HM 6.7.1 |
| Supply | 3.135 to 3.465 V, able to give 500 mA, at least 22 µF | HM 4.1 |
| Dual antenna power | 600 mW with GPS and GLONASS, 785 mW with all signals | HM |
| Antenna supply pin VANT | 3.0 to 5.5 V, 150 mA for both antennas | HM |
| Net gain ahead of the receiver | 15 to 35 dB, less than 5 dB between the antennas | HM |
| Internal oscillator | link 47 to 48 and 50 to 51 | HM 4 |
| Event inputs | 5 ms between events on one pin, 20 events per 100 ms in total | HM 4.6 |
| Reserved pads | left open | HM 4 |
| Moisture level | MSL 3 | HM 6.4.2 |

**No backup supply.** The task asked for one. The module has no backup supply pin. It keeps the ephemeris in its own non-volatile memory (RG). So there is no battery or supercapacitor on the board.

**Antennas.** The spec names two u-blox ANN-MB2-00 with 5 m cable. Their total gain is about 23 dB after the cable (EX), inside the 15 to 35 dB window. They need 3 to 5 V and 15 mA each (EX). VANT comes from +3V3A through FB1, C19, C20 and C21, and the module feeds it to both antenna pins. If you shorten the cables, check the 35 dB limit again.

**ESD.** The antenna pins already meet IEC 61000-4-2 class 4 (HM). D4 and D5 (0.10 pF, named in HM appendix C) add protection at the connectors.

**Antenna connectors.** J2 and J3 are Amphenol 132134 straight through-hole jacks on the underside. The footprint is the KiCad one. Only its 3D model was changed, to the 132134-11 of the same family.

- The first layout had edge jacks (132289). They left 5.5 to 6.8 mm between J2 and the dome wall, too little for a plug.
- The centre pin passes the board as a short coaxial line: 1.5 mm hole, 3.8 mm opening in the planes. That is 26 ohm over 1.6 mm. The calculated return loss at 1.6 GHz is 22 dB (CALC). Capacitance of the pad ring is not included.
- Amphenol's own part page gives 9 GHz, distributors give 18 GHz (EX). Both are far above the 1.6 GHz used here.

**Reset.** GNSS_nRST has a 10k pull-up to +3V3A. The microcontroller drives it open drain.

**PPS.** PPS1 goes through R11 (33 ohm) to the microcontroller and to the mux U9. The PPS outputs give 8 mA at most (HM).

**Events.** U5 buffers FSYNC to EVENTA and the microcontroller's own PPS to EVENTB. The receiver stamps both with GNSS time, so the trigger can be checked every second against the source. FSYNC gives one edge per 33.3 ms and stays inside the event limits. U5 runs from +3V3A and has power-off protection, so it cannot feed the receiver while that rail is off.

**LEDs.** GPIO1 and GPIO2 drive the FIX and RTK LEDs, active low.

### 3.3 Microcontroller (sheet 3)

U6 is an STM32G474CET3, the version for -40 to 125 °C (EX). It has the same pins, package and memory as the STM32G474CET6 for 85 °C. The library symbol has the name of the CET6. One 32-bit timer, TIM2, does all timing. At 170 MHz one step is 5.88 ns and the counter wraps after 25.3 s (CALC).

| TIM2 channel | Direction | Signal |
|---|---|---|
| 1 | capture | GNSS PPS |
| 2 | capture | IMU data ready, INT1 |
| 3 | compare | FSYNC, 30 Hz |
| 4 | compare | Holdover PPS, PPS_SYN |

All four share one counter, so no offset between timers has to be measured.

**PPS selection.** U9 (74LVC1G157) sends the GNSS pulse straight to the cable. When GNSS is lost the firmware sets PPS_SEL and the board's own PPS goes out. R16 selects the GNSS pulse while the microcontroller is in reset.

**Crystal Y1.** 16 MHz, 8 pF, 10 ppm, -40 to 85 °C (EX).

- Load capacitors: 2 x (8 pF - 3 pF stray) = 10 pF. The stray value is assumed.
- Needed transconductance: 4 x ESR x (2 pi f)^2 x (C0 + CL)^2 = 0.98 mA/V with 200 ohm and C0 = 3 pF. The limit of 1.5 mA/V for this chip is MEM. With C0 = 7 pF the crystal would not meet it.

**Boot.** BOOT0 is held low by R15. Bridge JP1 during reset to start the ROM loader.

**Supply monitor.** VIN_FLT is divided by 7.67. The ADC range ends at 25.3 V. At the 24.4 V clamp the pin sees 3.18 V.

**Serial series resistors.** R20 and R22 (1k) limit the current into the receiver if the microcontroller drives a line while the receiver is off. At 921600 baud, 1k with 20 pF gives 20 ns, which is 2 % of a bit.

### 3.4 IMU and temperature (sheet 4)

U7 is a TDK IIM-42652 on SPI1.

| Item | Value | Source |
|---|---|---|
| Temperature range | -40 to 105 °C | EX |
| Supply | 1.71 to 3.6 V | EX |
| SPI clock | up to 24 MHz. Start with 10 MHz | EX |
| Gyroscope noise | 3.8 mdps per root Hz | EX |
| Accelerometer noise | 70 µg per root Hz | EX |

It was chosen over the ICM-45686 and BMI088 because it is an industrial part and has a symbol in the library. Its data-ready line INT1 goes to a TIM2 capture input, so every sample gets a time stamp on the PPS time base. INT2 goes to PB2. PB2 can capture it or give the IMU a 32.768 kHz clock from TIM5.

FB3, C35, C36 and C37 filter its supply. U8 (TMP102, I2C address 0x48) measures the board temperature 5 mm from the IMU. Use it to correct drift.

### 3.5 Cable link (sheet 5)

| Pair | Driver | Direction | Termination |
|---|---|---|---|
| TX | U10 THVD1451 | to RK-NET | 120 ohm on RK-NET (R105) |
| RX | RK-NET | to RK-NAV | R34, 100 ohm, here |
| PPS | U11 THVD1450 | to RK-NET | 120 ohm on RK-NET (R108) |
| FSYNC | U12 THVD1450 | to RK-NET | 120 ohm on RK-NET (R111) |

RK-NET also has two 680 ohm bias resistors per pair, so each driver sees about 110 ohm (CALC). The values were read from the RK-NET BOM.

U11 and U12 always drive. Each pair has an SM712 at the connector. The receiver in U10 reads high when the cable is open (EX), so the UART stays idle.

## 4. Connectors

### J1, cable to RK-NET J7

Molex Nano-Fit 2 x 5, 2.50 mm, vertical, **natural colour**, gold plated 0.38 µm, 105310-2210 (EX), on the underside. RK-NET J7 has the same order code. The radar connector J6 beside J7 on RK-NET is black and has another key, so the two plugs cannot be swapped.

**Use gold plated terminals at both ends.** Molex says never to mate tin with gold in this family (EX). Plug: natural housing 105308-2210 with gold plated terminals, for 24 AWG 105300-1200 (EX).

| Point | State |
|---|---|
| Natural mates only with natural, black only with black | Confirmed in the words of the maker, read in a search excerpt of a Molex brochure: "you cannot mix colors. Natural mates to natural, and black mates to black" (EX, [brochure](https://www.content.molex.com/dxresources/93f0/93f0a0be-dcf0-4354-95a0-5a7c41e2d59e.pdf)) |
| Order codes of the natural header, plug housing and gold terminals | Distributor listings (EX) |
| The holes in the board are the same for the black and the natural header | **Not confirmed.** The KiCad footprint covers 105310-xx10, all colours, and names one Molex drawing for the family |

**Before the order:** open the Molex drawings of 105310 and 105308. Compare the pin holes (1.2 mm), the peg hole (1.3 mm, 1.34 mm beside the pin row) and the key of both colours with the footprint. If the holes differ, the footprint must change before the boards are made. If the key does not hold, use headers with 2 x 6 pins here and at RK-NET J7.

| Pin | Signal | Direction | Note |
|---:|---|---|---|
| 1 | +12V | in | Resettable fuse on both boards: 0.75 A hold on RK-NET, 1.1 A hold here |
| 2 | GND | - | |
| 3 | TX_P | out | UART data, RK-NAV to RK-NET |
| 4 | TX_N | out | |
| 5 | RX_P | in | UART data, RK-NET to RK-NAV |
| 6 | RX_N | in | |
| 7 | PPS_P | out | Rising edge of P marks the second |
| 8 | PPS_N | out | |
| 9 | FSYNC_P | out | Rising edge of P starts the exposure |
| 10 | FSYNC_N | out | |

Pin 1 has a square pad and a "1" on both sides of the board. From below, the pin row runs from right to left. The footprint counts 1 to 5 along one row and 6 to 10 along the other. Twist 3 with 4, 5 with 6, 7 with 8 and 9 with 10. Pins 5 and 6 are at opposite ends of the housing, so keep their untwisted part short.

### J2 and J3, antennas

| Connector | Antenna | Position in the pod | Supply on the centre pin |
|---|---|---|---|
| J2 MAIN | rear | x = -118 mm, y = 0 | about 3.3 V from VANT |
| J3 HEADING | front | x = +118 mm, y = 0 | same |

- **Order.** The receiver's default is the main antenna behind the heading antenna, in line with the vehicle (RG 1.7). With this order the heading needs no offset. The underside is marked REAR ANTENNA at J2 and FRONT ANTENNA at J3. Swapping the cables turns the heading by 180 degrees.
- **Spacing.** The antennas are 236 mm apart. The product brief gives 0.15 degrees RMS at 1 m. Scaled with the distance this is **0.64 degrees RMS** under open sky (CALC). Expect more in the pod.
- **Plug.** Angled SMA plug, at most 13 mm high above the jack, on 50 ohm coax. The type is not chosen yet. A straight plug does not fit: it needs 44.6 mm below the board (jack 9.6, plug 20, bend of the cable 15, all assumed), and the cup has 31.4 mm. In the CAD both plugs point to the rear and do not touch each other. The ANN-MB2-00 is listed with an SMA connector on 5 m of cable (EX): order a short version or cut the cable and fit the angled plug.
- The jacks are 11.8 mm apart. Nuts of 9.2 mm over the corners have 2.6 mm between them. Use a slim 8 mm spanner before the board is mounted.

### J4, SWD

Samtec FTSH-105-01-L-DV, 1.27 mm, standard 10 pin layout.

| Pin | Signal | Pin | Signal |
|---:|---|---:|---|
| 1 | +3V3D | 2 | SWDIO |
| 3 | GND | 4 | SWCLK |
| 5 | GND | 6 | not connected |
| 7 | not connected | 8 | not connected |
| 9 | GND | 10 | NRST |

## 5. Stack-up and impedance

| Layer | Copper | Use |
|---|---|---|
| F.Cu | 35 µm | Parts, signals, 50 ohm tracks, ground fill |
| prepreg | 0.2104 mm, er 4.4 | |
| In1.Cu | 15.2 µm | Ground, whole board |
| core | 1.065 mm, er 4.6 | |
| In2.Cu | 15.2 µm | +3V3D, with areas for +3V3A and for ground under the antenna inputs |
| prepreg | 0.2104 mm, er 4.4 | |
| B.Cu | 35 µm | Signals and ground fill |

Finish is ENIG. The antenna tracks are coplanar waveguides on F.Cu, 0.38 mm wide with a 0.25 mm gap and ground on In1. At each SMA pin the planes have a round opening of 3.8 mm, see section 3.2.

| Impedance of the antenna tracks | Value (CALC) |
|---|---:|
| 0.38 mm wide, as drawn, field solution with 35 µm copper, 15 µm solder mask and the ground at the sides | about 46 ohm (45.4 in [check_rk_nav.py](check_rk_nav.py), 45.6 in the [signal check of all boards](../tests/signal-and-fab.md)) |
| The same track without mask and side ground | about 49 ohm |
| Formula for thin copper without mask | 50.7 ohm. Too high, only for comparison |
| 0.32 mm wide, field solution with mask | about 50 ohm |

The 46 ohm would do as well: the return loss of the 8.65 mm track is 26 dB or better against 50 ohm (CALC). The signal check of all boards gives 31 dB at 1.575 GHz. Order the board with controlled impedance, 50 ohm ±10 %, on these two tracks. The manufacturer changes the width to reach the target with the laminate in use.

**Order notes.** The board file asks for filled and capped vias. Not every board maker reads that from the files, so the gerber zip holds these notes as plain text. They are the file [order-notes.txt](order-notes.txt). [order_notes.py](../rk-net/order_notes.py) in the RK-NET folder compares them with the drill file, the job file, the board file and this section, and then puts them into the zip:

```text
RK-NAV rev A, notes for the board maker. Please confirm every point before production.

1. Board: 60 x 60 mm, 4 layers, 1.6 mm, tolerance 10 %, ENIG, green mask, white print. Layer order, dielectrics and copper weights
   stand in rk-nav-job.gbrjob. Outer copper 35 um finished, inner copper 15 um.
2. Fill all vias: 366 holes of 0.25 mm (T1 in rk-nav-PTH.drl). Resin filled, copper capped and plated flat, IPC-4761 type VII.
   93 of the vias open into solder pads of 57 parts, some of them only 0.25 mm wide. An open or only tented hole there is not allowed.
3. Do not fill the holes of T2 to T6 (0.50, 1.20, 1.50, 1.70 and 3.20 mm) and the hole in rk-nav-NPTH.drl. They take pins and screws.
4. Controlled impedance, single line, 50 ohm, 10 %, on F.Cu over In1: the two antenna tracks from J2 and J3 to U4, 0.38 mm wide with
   ground at 0.25 mm on both sides. Our calculation with solder mask gives 45 ohm for 0.38 mm and 50 ohm for 0.32 mm. The maker may
   adjust the width of these two tracks between 0.30 and 0.42 mm to reach the target.
   Send the stack-up and the impedance report with the boards.
5. Smallest track 0.15 mm, smallest gap 0.15 mm, smallest via ring 0.125 mm.
6. The four strips without solder mask along the edges stay bare ENIG. A metal cover sits on them.
7. Panel: a frame with conveyor rails and tooling holes. Pads end 0.3 mm from the board edge, so nothing may be cut into the board.
8. Electrical test of every board against the netlist in the gerber attributes.

If the drawing data or the job file say something else, these notes count. Ask before you change anything.
```

The RS-422 tracks are 13 to 28 mm long on the board. That is short against their edges at 921600 baud, so they have no controlled impedance.

## 6. Placement and layout rules used

- Antenna inputs and receiver are at the front (top of the image). The converter is on the other side of the board, 33 mm from the centre of the receiver.
- Both antenna tracks are 8.65 mm long with ground vias on both sides and a wall of vias between the inputs.
- **Connectors point down.** There are 18 mm between the board and the lidar plate above it and 31.4 mm between the board and the bottom of the cup ([top.py](../../mechanical/pod/top.py)). J1 with its plug takes 21.3 mm (EX) and leaves 10 mm for its wires. Jack and angled antenna plug take 22.6 mm and leave about 9 mm. The cables leave the cup through three glands in its sides.
- **Shielding.** The antennas are about 120 mm from the board, closer than the 1 m at which the manual asks for a shielded box (HM 5.4.4). All converters, the crystal and the microcontroller are on top, under the cover. The ground plane In1 covers the whole board and closes the box from below.
- Converter, crystal and antenna nets have no track on the underside (checked by script). The IMU clock is on the top side. FSYNC, the PPS nets and the IMU data lines still run on the underside for 7 to 23 mm each, with ground beside them.
- The IMU centre is at (30.0, 33.0) mm, 3 mm from the board centre. The CAD puts this point on the lidar axis. **Do not move it** without changing `imu_at` of RK-NAV in [spec.yaml](../../spec/spec.yaml).
- The IMU is 33 mm or more from every screw hole. It is 17 mm or more from U1, L2 and U3, and 10 mm from U2 (0.09 W).
- The IMU is only about 4 mm from the edge of the receiver, which gives off 0.79 W, and about 5 mm from the microcontroller package. Both are steady loads, so expect a slow bias change in the first minutes, not noise. This is the price of a 60 mm board with the IMU on the lidar axis.
- The hot loop of the converter (C2, C3, U1) is on one layer. C2 sits 1.9 mm from U1.
- FB1 and the antenna supply are next to the receiver's VANT pin.
- Each supply pin of the microcontroller has its own 100 nF capacitor.
- Both load capacitors of the crystal are next to it, on the top side.
- Ground vias every 4 mm join the four layers. The ground strip has one every 3 mm.
- **All vias are filled and capped** (order notes in section 5). 93 vias with a 0.25 mm drill open into solder pads of 57 parts, three of them into pads of the IMU U7. Without the filling the solder of such a small pad can run into the hole and leave the joint open.

**Isolation slot around the IMU.** There is no slot in revision A. A U-shaped slot lowers the stress that reaches the IMU when the screws are tightened or the board warms up. It also makes the IMU part of a flexible tongue that can resonate, and it cuts the ground under the SPI lines. For a board this small, held by four screws, this design relies on distance from the screws and on a bias estimate at start. If the bench test in step 11 shows a bias change after tightening, add a slot 1.0 mm wide on three sides of a 10 x 10 mm area, with the opening towards the microcontroller, and measure the resonance.

Track widths against IPC-2221 for 20 °C rise (CALC, from the finished board file):

| Net | Peak current | Narrowest track | Needed on outer layer |
|---|---:|---:|---:|
| +12V | 0.30 A | 1.5 mm | 0.04 mm |
| VIN_F, VIN | 0.30 A | 0.5 mm | 0.04 mm |
| VIN_FLT | 0.30 A | 0.3 mm | 0.04 mm |
| VPRE | 0.70 A | 0.3 mm | 0.12 mm |
| +3V3A | 0.56 A | 0.25 mm | 0.09 mm |
| +3V3D | 0.16 A | 0.3 mm | 0.02 mm |
| VANT | 0.05 A | 0.3 mm | below 0.01 mm |

The main current of the 3.3 V rails flows in the In2 areas. An inner track for 0.6 A needs 0.59 mm; the narrowest neck of the +3V3A area is drawn 5.5 mm wide, less the holes of the vias in it.

## 7. Power and thermal budget

| Load | Rail | Typical mA | Peak mA | Source |
|---|---|---:|---:|---|
| Receiver | +3V3A | 238 | 500 | 785 mW and supply demand, HM |
| Two antennas | +3V3A | 30 | 50 | EX, peak assumed |
| IMU | +3V3A | 1 | 2 | MEM |
| Two GNSS LEDs | +3V3A | 3 | 3 | CALC |
| Microcontroller | +3V3D | 45 | 60 | MEM |
| Three line drivers | +3V3D | 78 | 90 | 2 to 2.4 V, counted with 100 ohm, the real load is 110 ohm. Plus own current, CALC and MEM |
| Temperature sensor, LEDs | +3V3D | 5 | 6 | CALC |
| Logic | +3V3D | 1 | 2 | MEM |

| Total | Typical | Peak |
|---|---:|---:|
| +3V3A | 272 mA | 555 mA |
| +3V3D | 129 mA | 158 mA |
| Input current at 12 V | 0.163 A | 0.290 A |
| Input power | 1.96 W | 3.48 W |

Assumed: converter efficiency 85 %, 0.4 V lost in the input diode and fuse. The peak adds all peaks at once.

| Heat source | Typical | Peak |
|---|---:|---:|
| U1 and L2 | 0.28 W | 0.51 W |
| U3 | 0.19 W | 0.39 W |
| U2 | 0.09 W | 0.11 W |
| D2 | 0.07 W | 0.12 W |

With an assumed 60 °C/W, U3 is 23 °C above the board at peak. With an assumed 230 °C/W, U2 is 26 °C above it. With an assumed 100 °C/W, U1 is 51 °C above it. The hottest place of the board is 87 °C at 50 °C ambient (table below). That gives 138 °C for U1 at peak, against a limit of 150 °C (MEM).

**Temperature in the pod.** Values of the [pod cooling estimate](../../mechanical/pod/cooling.md) in the sun, for T4000 / T5000 (CALC, never measured):

| Place | 45 °C ambient | 50 °C ambient | Limit |
|---|---:|---:|---:|
| Air around the board, in the model | 56 / 56 °C | 60 / 61 °C | |
| Lidar housing, on the plate above the board | 70 / 72 °C | 75 / 77 °C | 85 °C (EX) |
| Receiver U4 | 73 / 75 °C | 78 / 80 °C | 85 °C |
| Hottest place of the board | 80 / 82 °C | 85 / 87 °C | |

- **U4 needs the gap pad P13** between receiver, cover and lidar plate. Without it U4 passes 85 °C as soon as the air at the board has 62 °C (CALC).
- The crystal Y1 and the fuse F1 limit the board to 74 °C air, with pad ([board temperatures](../../mechanical/pod/board-temperatures.md)). The microcontroller and the ceramic capacitors go to 125 °C.
- The host switches the lidar to standby when U8 reads more than 82 °C and off above 85 °C, because the lidar is the larger heat source at the plate.
- F1 loses hold current with heat: about 0.7 A at 70 °C and 0.50 to 0.60 A at 85 °C (EX, two copies of the maker's table for this family). The peak input current is 0.290 A, so there is margin.

The board loses heat through pad P13, the four screw places and the ground strip into the cover and the lidar plate. Do not press a pad on the board below the IMU.

## 8. Test points

| Point | Net | Position mm | Expected |
|---|---|---|---|
| TP1 VIN | VIN_FLT | 3.0, 47.6 | input minus about 0.4 V |
| TP2 4V0 | VPRE | 3.0, 37.6 | 3.91 to 4.12 V |
| TP3 3V3D | +3V3D | 23.4, 30.4 | 3.3 V |
| TP4 3V3A | +3V3A | 3.0, 27.0 | 3.24 to 3.41 V |
| TP5, TP6, TP9 | GND | left edge, right edge, middle | 0 V |
| TP7 PPS | PPS_OUT | 47.8, 35.0 | 1 Hz pulse, 100 ms wide |
| TP8 FSYNC | FSYNC | 41.6, 35.0 | 30 Hz pulse |

## 9. LEDs

| Label | Part | Meaning | Driven by |
|---|---|---|---|
| PWR | D3 | +3V3D is on | rail |
| FIX | D6 | Position solution | receiver GPIO1, active low |
| RTK | D7 | RTK fix | receiver GPIO2, active low |
| SYN | D8 | Time base is locked to PPS | PB13, active low |
| FLT | D9 | Fault | PB14, active low |

## 10. Assembly notes and options

- All surface mount parts are on the top side. One reflow pass. J1, J2 and J3 are fitted from below and soldered on the top side.
- U4 is MSL 3. If it has been open too long, bake it for 6 hours at 125 °C (HM 6.4).
- The manual says not to put a heat sink on U4 (HM). Pad P13 presses softly on it and carries its heat to the cover. Ask the maker if that is allowed before you order (section 14, item 9).
- Use no-clean solder paste and do not wash the board. Water, solvents or ultrasound void the receiver warranty (HM 6.7.3). Ultrasound can also break the IMU (MEM).
- Hand solder J1, J2 and J3 after reflow.
- Fit the SMA jacks flat against the underside before soldering.
- Keep solder, flux and coating off the bare ground strips.
- Connect J1, J2 and J3 before the board is screwed below the lidar plate and the cup goes on. They cannot be reached afterwards.
- The cover hides J4, JP1, the LEDs and the test points. Load the boot loader and do the bring-up before the cover goes on.
- Do not use conformal coating on or near U4. It voids the warranty (HM 6.7.4). Keep it off U7 too, because it adds stress. The pod has to keep water away: the board sits in the cup RK1-107 with a cord seal and glands, and the cup breathes through a membrane. It is not tested, and condensation is still possible.
- Four screws M3 x 20 go from below through the board and the cover into the lidar plate. Tighten them crosswise with 0.8 Nm and thread lock, as in the [parts list](../../mechanical/pod/parts.csv).
- Every fitted line of the BOM has an order code. The codes of resistors and capacitors come from [passives.csv](../tools/kigen/passives.csv). The [README](../tools/README.md) says how each code was found and lists second sources. All ceramic capacitors are made for 125 °C. C3 and C4 are up to 1.8 mm high (EX). Codes with the mark "rule" in the table were not looked up. Check the stock and the life cycle of all codes before the order.

### Metal cover

| Item | Requirement |
|---|---|
| Shape | Box open at the bottom, 59.6 x 59.6 mm outside, 10 mm high, 1.5 mm wall, four spacers for the screws, as drawn in `nav_cover()` of [top.py](../../mechanical/pod/top.py). Part RK1-108 |
| Block over U4 | Ends 3.4 ±0.1 mm above the rim, for pad P13, 1.0 mm pressed |
| Material | Aluminium EN AW-6061 in the CAD. The manual warns against iron based cans near the receiver (HM 5.4.1) |
| Contact | Conductive gasket, about 1 mm wide, on four bare gold strips of 55.6 x 1.2 mm, centred 0.9 mm from each edge |
| Surface | Bare or chromate converted where it touches the gasket. Paint and anodising insulate |
| Inner height | 8.5 mm. The tallest parts are J4 and the solder ends of J1. Measure them on the first board |
| Openings | Only the four screw holes |

The clamping force and the gasket part are not chosen yet.

| Option | Change |
|---|---|
| Single antenna test | Leave J3 open and use `setFrontendMode, SingleAnt` |
| Shorter antenna cable | Fit an attenuator in the cable if the net gain exceeds 35 dB |
| ROM loader | Bridge JP1 during reset, remove it afterwards |
| Lower IMU drift | The kit research proposed a Murata SCH16T-K01. It needs a new footprint and firmware |

## 11. Bring-up

You need a supply with current limit, a multimeter, an oscilloscope with two channels, an SWD probe, two antennas with open sky and an RS-422 to USB adapter. All readings below are calculated. Replace them with measured values after the first board.

1. **Before power.** Measure the resistance from TP1, TP2, TP3 and TP4 to GND. None may be below 100 ohm after the capacitors have charged. Check pin 1 of U4 and the polarity of D1, D2 and the LEDs.
2. **First power, no antennas.** Set 12.0 V with a 0.15 A limit at J1 pins 1 and 2. The limit may be reached for some milliseconds. Expect 0.05 to 0.15 A with an empty microcontroller. PWR lights.
3. **Rails.** TP1 11.4 to 11.8 V, TP2 3.91 to 4.12 V, TP3 3.23 to 3.37 V, TP4 3.24 to 3.41 V. If TP4 is outside 3.135 to 3.465 V, stop. The receiver can be damaged.
4. **Undervoltage lockout.** Lower the input. The converter stops near 7.6 V at TP1. Raise it. It starts near 8.3 V at TP1. The input at J1 is 0.2 to 0.5 V higher.
5. **Reverse supply.** With a 50 mA limit, swap the poles. No current may flow except through D1, which conducts forward and pulls the supply to about 1 V. Do this once and only with the limit set.
6. **Ripple.** Measure TP4 with a short ground spring. Expect a few millivolts at 1.2 MHz on TP2 and less than 1 mV on TP4.
7. **Microcontroller.** Connect SWD. Read the device ID. Load a test program that starts the crystal and gives the 170 MHz clock divided by 1000 on FSYNC. Expect 170.000 kHz ±10 ppm. A larger error means wrong load capacitors.
8. **Receiver.** Raise the current limit to 0.35 A. Send `getReceiverCapabilities` on COM1 at 115200 baud, the default rate (RG 1.2.1), and expect a reply. Send the commands from section 12.3. Connect both antennas under open sky. Total input current is about 0.16 A. FIX lights in about one minute.
9. **Antenna supply.** Measure the centre pin of a SMA adapter against its shell. J2 and J3 must be used from below. Expect a little less than TP4, at least 3.0 V, with an antenna connected. The drop inside the module is not known.
10. **Heading.** Put the antennas 236 mm apart as in the pod, J2 at the rear, J3 at the front. Compare the reported heading with a known line. Expect about 0.64 degrees RMS under open sky (scaled from 0.15 degrees at 1 m). Then repeat it in the pod with the lidar in place, because the lidar hides 11.9 % of the sky above 10 degrees from each antenna. If it is off by 180 degrees, J2 and J3 are swapped. If it is off by 90 degrees, an old attitude offset is stored in the receiver.
11. **IMU.** Read the WHO_AM_I register and compare it with the datasheet. At rest the length of the acceleration vector is 9.81 m/s2 within 1 %. Record the gyroscope bias, tighten the four screws, and record it again. Then turn the board by hand around each axis and check the signs against section 12.4.
12. **PPS and FSYNC.** Trigger the scope on TP7. TP8 must show 30 pulses per second. The first edge must be within 100 ns of the PPS edge once the firmware is locked. Read the event time from the receiver and compare it with the plan.
13. **Holdover.** Remove both antennas. The SYN LED must change and PPS must continue on TP7 without a missing or double pulse. Connect the antennas again and check that the time returns without a jump larger than the limit set in firmware.
14. **Cable link.** With 110 ohm across pins 3 and 4, 7 and 8, 9 and 10, the difference voltage must be at least 1.5 V. Then connect RK-NET and run the link at 921600 baud for one hour. No CRC errors are allowed.
15. **Hot test.** Run the board with its cover, pad P13 and a metal plate as in the pod at 75 °C air for two hours with 12.0 V. Without pad and plate U4 passes its limit. F1 must not trip. Record TP2, TP4 and the receiver temperature. The model expects 61 °C air at 50 °C ambient, so this is the hard case.
16. **Interference in the closed pod.** Record C/N0 of all satellites and the receiver spectrum with the pod closed and all kit boards, cameras, radars and the lidar running. Compare with the same antennas 1 m away from the pod. Repeat with the RK-NAV cover removed. No limit is set yet. Look first at multiples of 1.2 MHz and at 1190 MHz, the seventh harmonic of 170 MHz.

## 12. Firmware interface

The program is in [firmware/rk-nav](../../firmware/rk-nav/README.md). It ran in a simulation and in an emulator, never on a board. The messages are in [PROTOCOL.md](../../firmware/protocol/PROTOCOL.md): 921600 baud, 8N1, COBS frames with CRC-32. RK-NAV loads the link to 15 % of its capacity, 25 % with raw GNSS data (CALC).

### 12.1 Pin map

The peripheral of each pin was checked against the KiCad symbol of this chip. The alternate function numbers are MEM.

| Pin | Port | Net | Peripheral | AF | Start state |
|---:|---|---|---|---:|---|
| 5, 6 | PF0, PF1 | HSE_IN, HSE_OUT | 16 MHz crystal | - | |
| 7 | PG10 | NRST | reset | - | |
| 8 | PA0 | GNSS_PPS | TIM2_CH1 | 1 | input |
| 9 | PA1 | IMU_INT1 | TIM2_CH2 | 1 | input |
| 10 | PA2 | FSYNC_MCU | TIM2_CH3 | 1 | low, 10k pull-down |
| 11 | PA3 | PPS_SYN | TIM2_CH4 | 1 | low, 10k pull-down |
| 12 | PA4 | IMU_nCS | GPIO | - | input until 3V3A_PG is high |
| 13 | PA5 | SPI_SCK_MCU | SPI1_SCK | 5 | same |
| 14 | PA6 | IMU_MISO | SPI1_MISO | 5 | input |
| 15 | PA7 | SPI_MOSI_MCU | SPI1_MOSI | 5 | input until 3V3A_PG is high |
| 16 | PB0 | VIN_SENSE | ADC1_IN15 or ADC3_IN12 | - | analog |
| 17 | PB1 | 3V3A_PG | GPIO | - | input |
| 18 | PB2 | IMU_INT2_MCU | TIM5_CH1 | 2 | input |
| 22 | PB10 | USART3_TX | to receiver COM1 | 7 | input until 3V3A_PG is high |
| 25 | PB11 | USART3_RX | from receiver COM1 | 7 | input |
| 26 | PB12 | 3V3A_EN | GPIO | - | high |
| 27 | PB13 | LED_SYNC | GPIO | - | high is off |
| 28 | PB14 | LED_FAULT | GPIO | - | high is off |
| 31 | PA9 | LINK_TX | USART1_TX | 7 | high |
| 32 | PA10 | LINK_RX | USART1_RX | 7 | input |
| 37, 38 | PA13, PA14 | SWDIO, SWCLK | debug | - | |
| 39 | PA15 | I2C_SCL | I2C1_SCL | 4 | open drain |
| 40 | PB3 | USART2_TX | to receiver COM2 | 7 | input until 3V3A_PG is high |
| 41 | PB4 | USART2_RX | from receiver COM2 | 7 | input |
| 42 | PB5 | GNSS_nRST | GPIO | - | open drain, released |
| 44 | PB7 | I2C_SDA | I2C1_SDA | 4 | open drain |
| 45 | PB8 | BOOT0 | - | - | low |
| 46 | PB9 | PPS_SEL | GPIO | - | low selects the GNSS PPS |

Pins 2, 3, 4, 29, 30, 33, 34 and 43 are free.

### 12.2 Rules for the firmware

- Keep every output towards the receiver and the IMU as an input, or low, until 3V3A_PG is high. The manual forbids driving RXD while the receiver has no supply.
- Set `UCPD1_DBDIS` at start. Otherwise the USB-C dead battery resistors load PB4 (MEM).
- PA15, PB3 and PB4 start as JTAG pins. Switch them to their functions. SWD stays available.
- Clock: 16 MHz / 4 x 85 / 2 = 170 MHz (MEM for the PLL limits).
- Measure the length N of each second in timer steps from the PPS. Trigger edge k of the next second is at PPS + round(k x N / 30). Do not reload a fixed count, because 170 MHz / 30 is not a whole number. This also removes the crystal error.
- Reject a PPS that is more than 50 ppm away from the last second. At start the PPS pins are open for about 1 s and then low for about 1 s (HM).
- Holdover: make the board's own PPS 100 ms wide too, and switch PPS_SEL only while both pulses are low. The [timing analysis](../../analysis/README.md) gives 69 s until the lidar limit and 155 s until the camera limit is reached with this type of crystal.
- For a 32.768 kHz IMU clock on PB2, divide 170 MHz by 5188 with TIM5.
- Board time stamps are taken by capture hardware. Do not stamp in an interrupt.

### 12.3 Receiver setup

Command names were read in RG. The values need a check on a real receiver.

| Command | Purpose |
|---|---|
| `setFrontendMode, DualAnt` | Two antennas. Takes effect after a reset |
| `setGNSSAttitude, MultiAntenna` | Heading from the two antennas |
| `setAttitudeOffset, 0, 0` | Main antenna behind the heading antenna, the default (RG 1.7). Send it anyway to clear an old value |
| `setPPSParameters, sec1, Low2High, 0, GPS, 60, 100` | 1 Hz pulse, 100 ms wide, stops after 60 s without time. The width must match `ts2phc.pulsewidth` in [ts2phc-rk1.conf](../../software/linux/host/root/etc/linuxptp/ts2phc-rk1.conf) |
| `setEventParameters, EventA, Low2High` | Stamp the rising edge of FSYNC |
| `setEventParameters, EventB, Low2High` | Stamp the holdover PPS |
| `setCOMSettings, COM1, baud921600` | Faster data |
| `setGPIO1Mode, GPO, nPVTLED` | FIX LED |
| `setGPIO2Mode, GPO, nRTKLED` | RTK LED. Command name taken from the GPIO1 command |
| `exeCopyConfigFile, Current, Boot` | Store |
| `exeResetReceiver, Hard, none` | Restart |

Use the SBF blocks PVTGeodetic, AttEuler and ExtEvent. With the antennas in line with the vehicle, the second angle of the receiver is pitch, not roll. Roll must come from the IMU.

### 12.4 Axes

Kit axes are x forward, y left, z up. The edge with J2 and J3 points forward. In the images x forward is up and y left is to the left. The IMU sits at rotation 0 in the footprint. Its own axis directions must be read from the axis drawing in the full datasheet and then turned in firmware. The board sends data in `imu_link` axes.

## 13. Verification results

Copied from [build-report.json](build-report.json) after the final build on 2026-12-25 with KiCad 10.0.6:

| Check | Result |
|---|---|
| Nets | 79, equal to the source |
| ERC | 0 messages, no overrides |
| DRC with schematic parity | 0 messages, no overrides |
| Unrouted | 0 |
| Track segments | 812 |
| Vias | 366 |
| Overall | ok: true |

**Changes on 2026-12-25.** The board was built again from the stored tracks. A script compared the new board file with the one before: all tracks, vias, pads, parts, positions and nets are the same. New are the mark for filled and capped vias, J1, F1, C3, C4, U6 and the order codes of the passive parts.

[check_rk_nav.py](check_rk_nav.py) on the same board file: all 36 checks PASS. It covers the J1 pinout and order code against RK-NET, termination, room down to the bottom of the cup, cover strips, nets on the underside, size, holes, receiver pads, voltage limits, crystal, antenna impedance, input current, track widths and antenna track length. [order_notes.py](../rk-net/order_notes.py): PASS, the order notes agree with the drill file, the job file, the board file and section 5. [fab_check.py](../tests/fab_check.py) for all boards: the gerbers and drill files match the board file, no error in BOM and placement.

The tracks of the autorouter are stored in [rk-nav.ses](rk-nav.ses). With `--reuse-route` the build takes them from there, so every build gives the same board. Without it the autorouter makes a new route, and a new route can need small corrections before DRC is clean. After a change of parts, nets or positions build without `--reuse-route` and copy the new session `b.ses` from the work folder of the build to `rk-nav.ses`.

These are rule checks and calculations. Nothing was measured.

Repeat them with these commands. Build RK-NET first, because the check reads its BOM:

```bash
cd hardware/roof_kit/electronics/tools
PYTHONPATH=. /opt/avkit/venv/bin/python -m kigen.build ../rk-nav/rk_nav.py --to out --reuse-route
PYTHONPATH=. /opt/avkit/venv/bin/python ../rk-net/order_notes.py ../rk-nav     # after every build, because the build writes a new zip
PYTHONPATH=. /opt/avkit/venv/bin/python ../rk-nav/check_rk_nav.py
```

## 14. Open items before ordering

| # | Item | Why it matters |
|---:|---|---|
| 1 | Compare the receiver footprint with the current Septentrio drawing, best with a 1:1 print and a real part | The most expensive part. Drawn by hand from one manual version |
| 2 | Crystal: ESR is 150 ohm in one source and 200 ohm in another, C0 is assumed. Confirm the 1.5 mA/V limit in the STM32G474 datasheet | The oscillator may not start in the cold |
| 3 | TPS7A91: dropout at 0.56 A, resistor table, noise | Headroom is 0.51 V |
| 4 | IIM-42652: use of pin 7, capacitors, axis drawing, WHO_AM_I | Pin 7 is tied to ground from the library symbol alone |
| 5 | THVD1450 and THVD1451: output voltage into 100 ohm with a 3.3 V supply | The excerpt did not state the supply for the 2 V value |
| 6 | F1: hold current at 85 °C in the present datasheet of the 1812L110/33MR | 0.50 A or more against a peak of 0.29 A, but read in excerpts only |
| 7 | J1 105310-2210 and its plug 105308-2210: compare holes, peg, key, gold plating and mated height in the Molex drawings (section 4, J1) | The hole pattern of the natural part is not confirmed. Tin and gold must not be mixed |
| 8 | Impedance: let the manufacturer confirm the stack-up and tune the two antenna tracks to 50 ohm | About 46 ohm as drawn (CALC) |
| 9 | Ask Septentrio if a soft gap pad may press on U4 (P13, 1.0 mm, 3 W/mK), and measure U4 in the closed pod | The manual says no heat sink. Without the pad U4 passes 85 °C at 62 °C air. With it 5 to 7 K are left at 50 °C ambient, the model is no more exact than that |
| 10 | Antenna gain, cable loss and connector type of the ANN-MB2-00 | Values come from excerpts. The 5 m cables are far too long for the pod: coil them or shorten them and check the 35 dB limit |
| 11 | IMU drift is not in the spec. Decide if holdover without GNSS needs a better IMU | The kit research named the SCH16T-K01 |
| 12 | Peak of 3.48 W at the cable | RK-NET must supply 0.3 A |
| 13 | Firmware and boot loader on a real board | They ran in a simulation and an emulator only |
| 14 | EMC and ESD tests | Not done |
| 15 | Interference from the kit into the antennas | They are 120 mm from this board and close to the other boards. The cover helps, the loss is unknown until step 16 |
| 16 | Metal cover: gasket, clamping force, height of J4 and of the J1 solder ends | Not designed in detail |
| 17 | Angled SMA plug, 13 mm high at most, for the cable of the antenna. Real height of the jack 132134, spanner access | The type is not chosen. 9.6 mm for the jack is not from a drawing that was opened |
| 18 | Heading accuracy of 0.64 degrees RMS or worse | The spec gives no limit. Decide if it is enough |
